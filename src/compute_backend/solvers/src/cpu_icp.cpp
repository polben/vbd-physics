#include "cpu_icp.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include "simulation_settings.h"

#include <Eigen/Core>
#include <vector>


namespace{
    void loadBuffer(
        Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& buffer,
        const std::vector<float3>& values)
    {
        assert(sizeof(float3) == 3 * sizeof(float));

        Eigen::Map<
            const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>
        > mapped(
            reinterpret_cast<const float*>(values.data()),
            values.size(),
            3
        );

        buffer = mapped;
    }

    void unloadBuffer(
        const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& buffer,
        std::vector<float3>& values)
    {
        assert(sizeof(float3) == 3 * sizeof(float));

        values.resize(buffer.rows());

        if (buffer.rows() == 0)
            return;

        Eigen::Map<
            Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>
        > mapped(
            reinterpret_cast<float*>(values.data()),
            buffer.rows(),
            3
        );

        mapped = buffer;
    }
}

CpuICP::CpuICP(SimulationContainer* simContainer) : SolverBase(simContainer){
    this->simContainer = simContainer;
}

void CpuICP::Integrate(SimulationSettings& stepSettings) {

    int numPositions = simContainer->GetPositions().size();

    ensureBufferSizes(numPositions);

    const std::vector<float3>& oldPositions = simContainer->GetPositions();
    const std::vector<float3>& oldVelocities = simContainer->GetVelocities();
    const std::vector<particleinfo>& infos = simContainer->GetInfos();
    const std::vector<distanceconstraint>& springs = simContainer->GetEdges();

    loadBuffer(positions, oldPositions);
    loadBuffer(velocities, oldVelocities);

    for (int i = 0; i < numPositions; ++i) {
        masses(i) = infos[i].mass;
    }

    inertaPrediction = positions + velocities * stepSettings.deltaTime;
    positionIterate = positions;

    int maxIterations = 200;
    int iterations = 0;
    float convergenceEpsilon = 0.0001;
    float alpha = 0.1;

    while(iterations < maxIterations){
        iterations++;

        gradient.setZero();

        inertalGradient();
        gravityGradient(stepSettings.deltaTime);
        barrierGradient(stepSettings);
        springGradient(springs, stepSettings);

        float maxGradient = gradient.rowwise().norm().maxCoeff();
        if(maxGradient <= convergenceEpsilon){
            break;
        }

        Eigen::MatrixXf trial = positionIterate - gradient * alpha;

        // 0 - 1 between old and new x
        float minToi = vertexTimeOfImpact(stepSettings, trial, positionIterate);

        if (minToi < 1.0f) {
            positionIterate = positionIterate - gradient * alpha * minToi * 0.99; // safety
            break;
        } else {
            positionIterate = trial;
        }
    }

    if(iterations >= maxIterations){
        std::cerr << "Failed to converge" << std::endl;
        return;
    }

    std::cout << "Iterations done: " << iterations << std::endl;

    velocities = (positionIterate - positions) / stepSettings.deltaTime;
    positions = positionIterate;

    unloadBuffer(positions, simContainer->WritablePositions());
    unloadBuffer(velocities, simContainer->WritableVelocities());
}

void CpuICP::springGradient(
    const std::vector<distanceconstraint>& springs,
    SimulationSettings& stepSettings)
{
    constexpr float stiffness = 10000.0f;
    constexpr float eps = 1e-8f;

    for (const auto& spring : springs)
    {
        const int a = spring.indexA;
        const int b = spring.indexB;

        const Eigen::Vector3f xa = positionIterate.row(a);
        const Eigen::Vector3f xb = positionIterate.row(b);

        const Eigen::Vector3f r = xb - xa;
        const float d2 = r.squaredNorm();

        if (d2 < eps)
            continue;

        const float d = std::sqrt(d2);
        const Eigen::Vector3f n = r / d;

        const float extension = d - spring.distance;

        const Eigen::Vector3f g = stiffness * extension * n * stepSettings.deltaTime * stepSettings.deltaTime;

        gradient.row(a) -= g;
        gradient.row(b) += g;
    }
}

// Gradients
void CpuICP::inertalGradient()
{
    gradient += masses.asDiagonal() * (positionIterate - inertaPrediction);
}

void CpuICP::gravityGradient(float deltaTime){
    const Eigen::RowVector3f gravity = {0.0f, 9.81f, 0.0f};

    gradient += masses * gravity * deltaTime * deltaTime;
}

void CpuICP::barrierGradient(const SimulationSettings& stepSettings){
    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> barrierGradient = barrierDerivative(positionIterate, stepSettings);

    gradient += barrierGradient * 1.0f;
}

Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> CpuICP::barrierDerivative(const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew, const SimulationSettings& stepSettings){
    
    auto boundaryBarrierDerivative = boundBarrierDerivative(xNew, stepSettings);
    
    auto primitiveBarrierDerivative = boundaryBarrierDerivative;
    
    primitiveBarrierDerivative.setZero();

    return boundaryBarrierDerivative + primitiveBarrierDerivative;
}

Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>
CpuICP::boundBarrierDerivative(
    const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew,
    const SimulationSettings& stepSettings)
{
    const float epsilon = 1e-4f;

    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> gradients(
        xNew.rows(), 3);

    for (Eigen::Index i = 0; i < xNew.rows(); ++i)
    {
        // X derivative
        Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> xPlus = xNew;
        Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> xMinus = xNew;

        xPlus(i, 0) += epsilon;
        xMinus(i, 0) -= epsilon;

        const float dPlusX = vertexBarrier(xPlus, stepSettings)(i);
        const float dMinusX = vertexBarrier(xMinus, stepSettings)(i);

        gradients(i, 0) = (dPlusX - dMinusX) / (2.0f * epsilon);


        // Y derivative
        xPlus = xNew;
        xMinus = xNew;

        xPlus(i, 1) += epsilon;
        xMinus(i, 1) -= epsilon;

        const float dPlusY = vertexBarrier(xPlus, stepSettings)(i);
        const float dMinusY = vertexBarrier(xMinus, stepSettings)(i);

        gradients(i, 1) = (dPlusY - dMinusY) / (2.0f * epsilon);


        // Z derivative
        xPlus = xNew;
        xMinus = xNew;

        xPlus(i, 2) += epsilon;
        xMinus(i, 2) -= epsilon;

        const float dPlusZ = vertexBarrier(xPlus, stepSettings)(i);
        const float dMinusZ = vertexBarrier(xMinus, stepSettings)(i);

        gradients(i, 2) = (dPlusZ - dMinusZ) / (2.0f * epsilon);
    }

    return gradients;
}

Eigen::VectorXf CpuICP::vertexDistance(const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew, const SimulationSettings& stepSettings){
    const Eigen::VectorXf groundDistances =
        vertexDistanceBound(xNew, stepSettings);

    return groundDistances;
}

Eigen::VectorXf CpuICP::vertexBarrier(const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew, const SimulationSettings& stepSettings){
    const Eigen::VectorXf groundBarrier = barrier(vertexDistanceBound(xNew, stepSettings), 0.5);

    return groundBarrier;
}


Eigen::VectorXf CpuICP::vertexDistanceBound(
    const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew,
    const SimulationSettings& stepSettings)
{
    const aabb& bounds = stepSettings.bounds;

    Eigen::VectorXf distances(xNew.rows());

    for (Eigen::Index i = 0; i < xNew.rows(); ++i)
    {
        const float x = xNew(i, 0);
        const float y = xNew(i, 1);
        const float z = xNew(i, 2);

        const float dx = std::min(
            x - bounds.min.x,
            bounds.max.x - x);

        const float dy = std::min(
            y - bounds.min.y,
            bounds.max.y - y);

        const float dz = std::min(
            z - bounds.min.z,
            bounds.max.z - z);

        distances(i) = std::min({dx, dy, dz});
    }

    return distances;
}

Eigen::VectorXf CpuICP::barrier(
    const Eigen::VectorXf& distances,
    float dhat)
{
    Eigen::VectorXf barrier(distances.size());

    for (Eigen::Index i = 0; i < distances.size(); ++i)
    {
        const float d = distances(i);

        if (d > 0.0f && d < dhat)
        {
            const float diff = d - dhat;

            barrier(i) =
                -diff * diff * std::log(d / dhat);
        }
        else
        {
            barrier(i) = 0.0f;
        }
    }

    return barrier;
}



float CpuICP::vertexTimeOfImpact(
    const SimulationSettings& stepSettings,
    const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew,
    const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xOld){

    float minToi = 1;

    float boundsTOI = simulationBoundTOI(stepSettings, xNew, xOld);
    float collisionTOI = 1;

    minToi = std::min(collisionTOI, boundsTOI);

    return minToi;
}

float CpuICP::simulationBoundTOI(
        const SimulationSettings& stepSettings,
        const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew,
        const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xOld){

    const aabb& bounds = stepSettings.bounds;

    float minTOI = 1.0f;

    const int vertexCount = static_cast<int>(xOld.rows());

    for (int i = 0; i < vertexCount; ++i)
    {
        const float3 p0(
            xOld(i, 0),
            xOld(i, 1),
            xOld(i, 2)
        );

        const float3 p1(
            xNew(i, 0),
            xNew(i, 1),
            xNew(i, 2)
        );

        const float toi = pointAabbExitTOI(p0, p1, bounds);

        minTOI = std::min(minTOI, toi);

        // Can't get earlier than this.
        if (minTOI <= 0.0f)
            return 0.0f;
    }

    return minTOI;
}

float CpuICP::pointAabbExitTOI(
    const float3& p0,
    const float3& p1,
    const aabb& bounds)
{
    // Already outside at the beginning of the step.
    if (p0.x < bounds.min.x || p0.x > bounds.max.x ||
        p0.y < bounds.min.y || p0.y > bounds.max.y ||
        p0.z < bounds.min.z || p0.z > bounds.max.z)
    {
        return 0.0f;
    }

    const float3 d = p1 - p0;

    float toi = 1.0f;

    // X
    if (d.x > 0.0f && p1.x > bounds.max.x)
    {
        const float t = (bounds.max.x - p0.x) / d.x;
        toi = std::min(toi, t);
    }
    else if (d.x < 0.0f && p1.x < bounds.min.x)
    {
        const float t = (bounds.min.x - p0.x) / d.x;
        toi = std::min(toi, t);
    }

    // Y
    if (d.y > 0.0f && p1.y > bounds.max.y)
    {
        const float t = (bounds.max.y - p0.y) / d.y;
        toi = std::min(toi, t);
    }
    else if (d.y < 0.0f && p1.y < bounds.min.y)
    {
        const float t = (bounds.min.y - p0.y) / d.y;
        toi = std::min(toi, t);
    }

    // Z
    if (d.z > 0.0f && p1.z > bounds.max.z)
    {
        const float t = (bounds.max.z - p0.z) / d.z;
        toi = std::min(toi, t);
    }
    else if (d.z < 0.0f && p1.z < bounds.min.z)
    {
        const float t = (bounds.min.z - p0.z) / d.z;
        toi = std::min(toi, t);
    }

    return std::clamp(toi, 0.0f, 1.0f);
}

void CpuICP::ensureBufferSizes(int numPositions){
    positions.resize(numPositions, 3);
    velocities.resize(numPositions, 3);
    positionIterate.resize(numPositions, 3);
    gradient.resize(numPositions, 3);
    inertaPrediction.resize(numPositions, 3);
    masses.resize(numPositions);
}
