#include "ipc_solver.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include <vector>

#include <Eigen/Core>

IpcSolver::IpcSolver(SimulationContainer* simContainer) : SolverBase(simContainer){
    this->simContainer = simContainer;

}

void IpcSolver::Integrate(SimulationSettings& stepSettings) {

    std::vector<float3> positions;
    simContainer->GetBufferManager()->getData(std::string(simContainer->POSITION_BUFFER), positions);

    std::vector<float3> velocities;
    simContainer->GetBufferManager()->getData(std::string(simContainer->VELOCITY_BUFFER), velocities);

    auto oldPositions = positions;
    auto oldVelocities = positions;

    Eigen::VectorXd x = packPositions(positions);

    // Current velocity
    Eigen::VectorXd v = packVelocities(velocities);

    
    // Predicted position using inertia only
    Eigen::VectorXd y = x + stepSettings.deltaTime * v;
    
    Eigen::Vector3d g(0.0, -9.81, 0.0);

    for (size_t i = 0; i < positions.size(); ++i)
    {
        y.segment<3>(3*i) += stepSettings.deltaTime * stepSettings.deltaTime
            * g;
    }

    // This will eventually become the Newton iterate
    Eigen::VectorXd xNew = y;




    int iterationsDone = 0;

    constexpr int MaxNewtonIterations = 100;
    constexpr double GradientTolerance = 1e-6;
    constexpr double StepTolerance = 1e-8;

    for (int i = 0; i < MaxNewtonIterations; ++i)
    {
        Eigen::VectorXd g = gradient(xNew, y, stepSettings.deltaTime);

        if (g.norm() < GradientTolerance)
            break;


        xNew = xNew - g * 0.1;

        iterationsDone++;

    }

    std::cout << "fame: " << simContainer->GetFrameNumber() << " it: " << iterationsDone << std::endl;


    std::vector<float3> newPositions(oldPositions.size());
    unpackPositions(xNew, newPositions);

    Eigen::VectorXd vNew = (xNew - x) / stepSettings.deltaTime;

    std::vector<float3> newVelocities(oldPositions.size());
    unpackVelocities(vNew, newVelocities);

    simContainer->GetBufferManager()->setData(std::string(simContainer->POSITION_BUFFER), newPositions);
    simContainer->GetBufferManager()->setData(std::string(simContainer->VELOCITY_BUFFER), newVelocities);

}

Eigen::VectorXd IpcSolver::gradient(
    const Eigen::VectorXd& x,
    const Eigen::VectorXd& y,
    double dt) const
{
    return inertialGradient(x, y)
        + dt * dt *
        (elasticGradient(x)
        + groundGradient(x));
}

Eigen::VectorXd IpcSolver::inertialGradient(const Eigen::VectorXd& x, const Eigen::VectorXd& y) const
{
    return x - y;
}

Eigen::VectorXd IpcSolver::elasticGradient(const Eigen::VectorXd& x) const
{
    std::vector<distanceconstraint> distanceConstraints = simContainer->GetEdges();
    
    Eigen::VectorXd g =
        Eigen::VectorXd::Zero(x.size());

    for (const distanceconstraint& spring : distanceConstraints)
    {
        addSpringGradient(g, x, spring);
    }

    return g;
}

void IpcSolver::addSpringGradient(
    Eigen::VectorXd& gradient,
    const Eigen::VectorXd& x,
    const distanceconstraint& spring) const
{
    Eigen::Vector3d xa = positionAt(x, spring.indexA);

    Eigen::Vector3d xb = positionAt(x, spring.indexB);

    Eigen::Vector3d d =
        xa - xb;

    double length =
        d.norm();

    if (length < 1e-12)
        return;

    Eigen::Vector3d n =
        d / length;

    Eigen::Vector3d force =
        10000 *
        (length - spring.distance) *
        n;

    gradient.segment<3>(3 * spring.indexA) += force;
    gradient.segment<3>(3 * spring.indexB) -= force;
}

inline Eigen::Vector3d IpcSolver::positionAt(
    const Eigen::VectorXd& x,
    int particle) const
{
    return x.segment<3>(3 * particle);
}

Eigen::VectorXd IpcSolver::groundGradient(const Eigen::VectorXd& x) const
{
    Eigen::VectorXd g =
        Eigen::VectorXd::Zero(x.size());

    for (size_t i = 0; i < simContainer->GetPositions().size(); ++i)
    {
        double y = x(3 * i + 1);

        if (y < 0.0)
        {
            double penetration = 0.0 - y;

            g(3 * i + 1) -=
                10000.0 * penetration;
        }
    }

    return g;
}