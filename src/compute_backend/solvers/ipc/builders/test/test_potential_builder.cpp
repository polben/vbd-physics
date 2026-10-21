#include "app.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "ipc_potentials.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "potential_builder.h"
#include "simulation_settings.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <memory>
#include <vector>


class PotentialBuilderTest : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: important: reverse order of destruction! segfault!

    PotentialBuilder* potentialBuilder;

protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        potentialBuilder = solver->GetPotentialBuilder();

    }

    void TearDown() override{
        

    }

};


TEST_F(PotentialBuilderTest, TestInertaPotential)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position(numElements);
    std::vector<dvec3> position0(numElements);
    std::vector<dvec3> velocity(numElements);
    std::vector<double> mass(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i);
        position0[i] = dvec3(i * 2);
        velocity[i] = dvec3(i * 3);
        mass[i] = (double)i;
    }

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->POSITION, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->VELOCITY, numElements, bm);
    ComputeUtilities::ensureBuffer<double>(solver->GetIpcUtils()->GetM(), numElements, bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->GetIpcUtils()->GetM(), mass);
    bm->setData(solver->POSITION, position0);
    bm->setData(solver->VELOCITY, velocity);

    double dt = 0.1;
    double Egpu_inerta = potentialBuilder->InertalPotential(solver->GetIpcUtils()->GetX(), dt);

    double Eexpected = 0.0;
    for(int i = 0; i < numElements; i++){
        double expectedPotential = SharedMath::inerta_potential(position[i], position0[i], velocity[i], dt, mass[i]);
        Eexpected += expectedPotential;
    }

    ASSERT_NEAR(Egpu_inerta, Eexpected, 1e-8);
    
}

TEST_F(PotentialBuilderTest, TestGravityPotential)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position(numElements);
    std::vector<double> mass(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i);
        mass[i] = (double)i;
    }

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<double>(solver->GetIpcUtils()->GetM(), numElements, bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->GetIpcUtils()->GetM(), mass);

    double dt = 0.1;
    dvec3 gravity = dvec3(0, -1.23, 2);

    double Egravity = potentialBuilder->GravityPotential(solver->GetIpcUtils()->GetX(), dt, gravity);

    double Eexpected = 0.0;
    for(int i = 0; i < numElements; i++){
        double expectedPotential = SharedMath::gravity_potential(position[i], gravity, mass[i])
            * dt * dt;

        Eexpected += expectedPotential;
    }

    ASSERT_NEAR(Egravity, Eexpected, 1e-8);

    
}

TEST_F(PotentialBuilderTest, TestSpringPotential)
{
    int numElements = 100;
    
    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i - numElements / 2.0);
    }

    std::vector<spring> springs;
    for(int i = 0; i < numElements; i++){
        for(int j = 0; j < numElements; j++){
            if(i == j){
                continue;
            }

            dvec3 p0 = position[i];
            dvec3 p1 = position[j];
            double dist = length(p0 - p1);
            spring s;
            s.a = i;
            s.b = j;
            s.dist = dist / 2; // note: tension springs with a smaller rest length
            springs.push_back(s);
        }
    }

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<spring>(solver->DISTANCE, springs.size(), bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->DISTANCE, springs);

    double dt = 0.1;
    double springStiffness = 10.0;
    
    double Espring = potentialBuilder->SpringPotential(solver->GetIpcUtils()->GetX(), dt, springStiffness);

    double Eexpected = 0.0;
    std::vector<double> expectedPotentials(numElements);
    for(const auto& spr : springs){
        dvec3 s0 = position[spr.a];
        dvec3 s1 = position[spr.b];
        double restLen = spr.dist;

        double springPotential = SharedMath::spring_potential(s0, s1, restLen, springStiffness);

        Eexpected += springPotential * dt * dt;
    }

    // todo: precision
    ASSERT_NEAR(Espring, Eexpected, 1e-5);

    
}

TEST_F(PotentialBuilderTest, TestGroundFieldPotential)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i - numElements / 2.0);
    }

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);

    double dt = 0.1;
    double groundHeight = 0.0;
    double groundStiffness = 10.0;
    double Eground_field = potentialBuilder->GroundFieldPotential(solver->GetIpcUtils()->GetX(), dt, groundHeight, groundStiffness);

    double Eexpected = 0.0;
    for(int i = 0; i < numElements; i++){
        double expectedPotential = SharedMath::ground_field(position[i], groundHeight, groundStiffness)
            * dt * dt;

        Eexpected += expectedPotential;
    }

    ASSERT_NEAR(Eground_field, Eexpected, 1e-8);

    
}

TEST_F(PotentialBuilderTest, CanBuildVolumePotentials){
    int numTets = 100;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position;
    for(int i = 0; i < numTets; i++){
        dvec3 v0 = dvec3(0,0,0) * (i + 1);
        dvec3 v1 = dvec3(0,1,0) * (i + 1);
        dvec3 v2 = dvec3(1,0,0) * (i + 1);
        dvec3 v3 = dvec3(1) * (i + 1);

        position.push_back(v0);
        position.push_back(v1);
        position.push_back(v2);
        position.push_back(v3);
    }

    std::vector<tetrahedron> tetras;
    for(int i = 0; i < numTets; i++){
        tetrahedron t;
        t.v0 = i * 4 + 0;
        t.v1 = i * 4 + 1;
        t.v2 = i * 4 + 2;
        t.v3 = i * 4 + 3;

        t.restVolume = SharedMath::signed_tetrahedron_volume(
            position[t.v0], position[t.v1], position[t.v2], position[t.v3]);

        t.restVolume /= 2; // tense volumes

        tetras.push_back(t);
    }

    std::string TETS = "testTetrahedralVolumeTets";
    std::string X = "testTetrahedralVolumeX";

    ComputeUtilities::ensureBuffer<tetrahedron>(TETS, numTets, bm);
    bm->setData(TETS, tetras);
    ComputeUtilities::ensureBuffer<dvec3>(X, position.size(), bm);
    bm->setData(X, position);
    
    double dt = 0.1;
    double volumeStiffness = 10.0;
    
    double Evolume = potentialBuilder->VolumePotential(X, TETS, dt, volumeStiffness);

    double Eexpected = 0.0;

    std::vector<double> expectedPotentials(numTets);
    for(int i = 0; i < numTets; i++){
        const auto& tet = tetras[i];

        dvec3 v0 = position[tet.v0];
        dvec3 v1 = position[tet.v1];
        dvec3 v2 = position[tet.v2];
        dvec3 v3 = position[tet.v3];
        double Vrest = tet.restVolume;

        double volumePotential = SharedMath::volume_potential(v0, v1, v2, v3, Vrest, volumeStiffness);

        Eexpected += volumePotential * dt * dt;
    }

    // todo: note: does not pass for large volumes (precision 1e-8) 
    ASSERT_NEAR(Evolume, Eexpected, 1e-5);

}

struct PotentialTestData
{
    std::vector<dvec3> currentPositions;
    std::vector<dvec3> initPositions;
    std::vector<dvec3> initVelocities;
    std::vector<double> masses;
    std::vector<grabconstraint> grabs;
    std::vector<tetrahedron> tets;
    std::vector<spring> springs;
};

PotentialTestData CreateUniformGrid(int gridSize, double scale = 1.0)
{
    if (gridSize < 2)
        throw std::invalid_argument("gridSize must be >= 2");

    if (scale <= 0.0)
        throw std::invalid_argument("scale must be > 0");

    PotentialTestData data;

    const int n = gridSize;
    const double spacing = scale;
    const int numParticles = n * n * n;

    data.initPositions.reserve(numParticles);
    data.currentPositions.reserve(numParticles);
    data.initVelocities.reserve(numParticles);
    data.masses.reserve(numParticles);

    auto idx = [n](int x, int y, int z) -> int
    {
        return x + n * (y + n * z);
    };

    // --------------------------------------------------
    // 1. Generate particles
    // --------------------------------------------------

    for (int z = 0; z < n; ++z)
    {
        for (int y = 0; y < n; ++y)
        {
            for (int x = 0; x < n; ++x)
            {
                dvec3 pos(
                    x * spacing,
                    y * spacing + 2.0 * spacing,
                    z * spacing
                );

                data.initPositions.push_back(pos);

                // Perturb current positions deterministically.
                data.currentPositions.push_back(
                    pos + dvec3(
                        0.03 * spacing * (y + 1),
                        0.02 * spacing * (x + 1),
                       -0.01 * spacing * (z + 1)
                    )
                );

                data.initVelocities.push_back(
                    dvec3(
                        0.1 * (x + 1),
                       -0.05 * (y + 1),
                        0.08 * (z + 1)
                    )
                );

                data.masses.push_back(
                    1.0 + 0.25 * (x + y + z)
                );
            }
        }
    }

    // --------------------------------------------------
    // 2. Generate springs
    // --------------------------------------------------

    auto addSpring = [&](int a, int b)
    {
        const double restLength =
            length(data.initPositions[a] - data.initPositions[b]);

        data.springs.push_back({
            a,
            b,
            static_cast<float>(restLength / 2.0),
            0.0f
        });
    };

    for (int z = 0; z < n; ++z)
    {
        for (int y = 0; y < n; ++y)
        {
            for (int x = 0; x < n; ++x)
            {
                const int a = idx(x, y, z);

                // Axis-aligned springs.
                if (x + 1 < n)
                    addSpring(a, idx(x + 1, y, z));

                if (y + 1 < n)
                    addSpring(a, idx(x, y + 1, z));

                if (z + 1 < n)
                    addSpring(a, idx(x, y, z + 1));

                // Face diagonals.
                if (x + 1 < n && y + 1 < n)
                    addSpring(a, idx(x + 1, y + 1, z));

                if (x + 1 < n && z + 1 < n)
                    addSpring(a, idx(x + 1, y, z + 1));

                if (y + 1 < n && z + 1 < n)
                    addSpring(a, idx(x, y + 1, z + 1));
            }
        }
    }

    // --------------------------------------------------
    // 3. Generate tetrahedra
    // --------------------------------------------------

    auto addTet = [&](int a, int b, int c, int d)
    {
        const dvec3& p0 = data.initPositions[a];
        const dvec3& p1 = data.initPositions[b];
        const dvec3& p2 = data.initPositions[c];
        const dvec3& p3 = data.initPositions[d];

        const double restVolume = std::abs(
            dot(
                p1 - p0,
                cross(p2 - p0, p3 - p0)
            )
        ) / 6.0;

        data.tets.push_back({
            a, b, c, d, restVolume / 2.0
        });
    };

    for (int z = 0; z + 1 < n; ++z)
    {
        for (int y = 0; y + 1 < n; ++y)
        {
            for (int x = 0; x + 1 < n; ++x)
            {
                const int a = idx(x,     y,     z);
                const int b = idx(x + 1, y,     z);
                const int c = idx(x + 1, y + 1, z);
                const int d = idx(x,     y + 1, z);

                const int A = idx(x,     y,     z + 1);
                const int B = idx(x + 1, y,     z + 1);
                const int C = idx(x + 1, y + 1, z + 1);
                const int D = idx(x,     y + 1, z + 1);

                // Five tetrahedra per cube.
                addTet(a, b, d, A);
                addTet(b, c, d, C);
                addTet(b, d, A, C);
                addTet(b, A, B, C);
                addTet(d, A, C, D);
            }
        }
    }

    // --------------------------------------------------
    // 4. Generate grab constraints
    // --------------------------------------------------

    auto addGrab = [&](unsigned int targetIndex, const dvec3& offset)
    {
        grabconstraint gc{};
        gc.targetIndex = targetIndex;
        gc.targetPos = data.initPositions[targetIndex] + offset;
        data.grabs.push_back(gc);
    };

    addGrab(
        idx(0, 0, 0),
        dvec3(0.2 * spacing, 0.1 * spacing, 0.0)
    );

    addGrab(
        idx(n - 1, n - 1, n - 1),
        dvec3(-0.1 * spacing, 0.0, 0.2 * spacing)
    );

    return data;
}


TEST_F(PotentialBuilderTest, PotentialEnergiesMatch)
{
    auto data = CreateUniformGrid(3, 1.0);

    const auto& bm = solver->BufferManager();

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), data.currentPositions.size(), bm);
    ComputeUtilities::ensureBuffer<double>(solver->GetIpcUtils()->GetM(), data.currentPositions.size(), bm);

    bm->setData(solver->POSITION, data.initPositions);
    bm->setData(solver->GetIpcUtils()->GetX(), data.currentPositions);
    bm->setData(solver->VELOCITY, data.initVelocities);
    bm->setData(solver->GetIpcUtils()->GetM(), data.masses);
    bm->setData(solver->GRAB_CONSTRAINTS, data.grabs);
    bm->setData(solver->TETRAS, data.tets);
    bm->setData(solver->DISTANCE, data.springs);

    // all terms
    SimulationSettings settings;

    double Ecpu = potentialBuilder->CpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    double Egpu = potentialBuilder->GpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    double Efast = potentialBuilder->FastGpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    ASSERT_NEAR(Ecpu, Egpu, 1e-10) << "CPU-slowGPU potential mismatch";
    ASSERT_NEAR(Ecpu, Efast, 1e-10) << "CPU-fastGPU potential mismatch";
    ASSERT_NEAR(Egpu, Efast, 1e-10) << "slowGPU-fastGPU potential mismatch";

    settings.doVolume = false;

    Ecpu = potentialBuilder->CpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Egpu = potentialBuilder->GpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Efast = potentialBuilder->FastGpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    ASSERT_NEAR(Ecpu, Egpu, 1e-10) << "CPU-slowGPU potential mismatch";
    ASSERT_NEAR(Ecpu, Efast, 1e-10) << "CPU-fastGPU potential mismatch";
    ASSERT_NEAR(Egpu, Efast, 1e-10) << "slowGPU-fastGPU potential mismatch";


    settings.doVolume = true;
    settings.doSprings = false;

    Ecpu = potentialBuilder->CpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Egpu = potentialBuilder->GpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Efast = potentialBuilder->FastGpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    ASSERT_NEAR(Ecpu, Egpu, 1e-10) << "CPU-slowGPU potential mismatch";
    ASSERT_NEAR(Ecpu, Efast, 1e-10) << "CPU-fastGPU potential mismatch";
    ASSERT_NEAR(Egpu, Efast, 1e-10) << "slowGPU-fastGPU potential mismatch";

    settings.doSprings = true;
    settings.doGroundField = false;

    Ecpu = potentialBuilder->CpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Egpu = potentialBuilder->GpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Efast = potentialBuilder->FastGpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    ASSERT_NEAR(Ecpu, Egpu, 1e-10) << "CPU-slowGPU potential mismatch";
    ASSERT_NEAR(Ecpu, Efast, 1e-10) << "CPU-fastGPU potential mismatch";
    ASSERT_NEAR(Egpu, Efast, 1e-10) << "slowGPU-fastGPU potential mismatch";

    settings.doGroundField = true;
    settings.doGravity = false;

    Ecpu = potentialBuilder->CpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Egpu = potentialBuilder->GpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Efast = potentialBuilder->FastGpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    ASSERT_NEAR(Ecpu, Egpu, 1e-10) << "CPU-slowGPU potential mismatch";
    ASSERT_NEAR(Ecpu, Efast, 1e-10) << "CPU-fastGPU potential mismatch";
    ASSERT_NEAR(Egpu, Efast, 1e-10) << "slowGPU-fastGPU potential mismatch";

    settings.doGravity = true;
    settings.doInerta = false;

    Ecpu = potentialBuilder->CpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Egpu = potentialBuilder->GpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Efast = potentialBuilder->FastGpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    ASSERT_NEAR(Ecpu, Egpu, 1e-10) << "CPU-slowGPU potential mismatch";
    ASSERT_NEAR(Ecpu, Efast, 1e-10) << "CPU-fastGPU potential mismatch";
    ASSERT_NEAR(Egpu, Efast, 1e-10) << "slowGPU-fastGPU potential mismatch";

    settings.doInerta = true;

    Ecpu = potentialBuilder->CpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Egpu = potentialBuilder->GpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    Efast = potentialBuilder->FastGpuPotentials(
        solver->GetIpcUtils()->GetX(), settings);

    ASSERT_NEAR(Ecpu, Egpu, 1e-10) << "CPU-slowGPU potential mismatch";
    ASSERT_NEAR(Ecpu, Efast, 1e-10) << "CPU-fastGPU potential mismatch";
    ASSERT_NEAR(Egpu, Efast, 1e-10) << "slowGPU-fastGPU potential mismatch";

}


