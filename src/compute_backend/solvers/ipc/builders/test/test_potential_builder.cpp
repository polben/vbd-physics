#include "app.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "ipc_potentials.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "potential_builder.h"
#include "shared_test.h"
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

TEST_F(PotentialBuilderTest, PotentialEnergiesMatch)
{
    auto data = SharedMath::CreateUniformGrid(3, 1.0);

    const auto& bm = solver->BufferManager();

    SharedMath::SetSystemData(solver.get(), data);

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


