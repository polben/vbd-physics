#include "app.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "ipc_potentials.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "potential_builder.h"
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

TEST_F(PotentialBuilderTest, TestReset)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    const auto& potentialEnergy = potentialBuilder->GetPotentialEnergyBuffer();
    const auto& barrierEnergy = potentialBuilder->GetBarrierEnergyBuffer();

    ComputeUtilities::ensureBuffer<double>(potentialEnergy, numElements, bm);
    ComputeUtilities::ensureBuffer<double>(barrierEnergy, numElements, bm);
    
    std::vector<double> initValues;
    for(int i = 0; i < numElements; i++){
        initValues.push_back(i);
    }

    bm->setData(potentialEnergy, initValues);
    bm->setData(barrierEnergy, initValues);

    std::vector<double> initPotentialGradients;
    bm->getData(potentialEnergy, initPotentialGradients);
    std::vector<double> initBarrierGradients;
    bm->getData(barrierEnergy, initBarrierGradients);
    
    for(int i = 0; i <numElements; i++){
        ASSERT_DOUBLE_EQ(initPotentialGradients[i], i);
        ASSERT_DOUBLE_EQ(initBarrierGradients[i], i);
    }
    
    potentialBuilder->ResetPotential(numElements);

    std::vector<double> actualPotentialGradient;
    bm->getData(potentialEnergy, actualPotentialGradient);
    std::vector<double> actualBarrierGradient;
    bm->getData(barrierEnergy, actualBarrierGradient);

    for(int i = 0; i <numElements; i++){
        ASSERT_DOUBLE_EQ(actualPotentialGradient[i], 0.0);
        ASSERT_DOUBLE_EQ(actualBarrierGradient[i], 0.0);
    }
    
}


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

    potentialBuilder->ResetPotential(numElements);

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->POSITION, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(solver->VELOCITY, numElements, bm);
    ComputeUtilities::ensureBuffer<double>(solver->GetIpcUtils()->GetM(), numElements, bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->GetIpcUtils()->GetM(), mass);
    bm->setData(solver->POSITION, position0);
    bm->setData(solver->VELOCITY, velocity);

    double dt = 0.1;
    potentialBuilder->InertalPotential(solver->GetIpcUtils()->GetX(), dt);

    std::vector<double> actualPotential;
    bm->getData(potentialBuilder->GetPotentialEnergyBuffer(), actualPotential);

    for(int i = 0; i < numElements; i++){
        double expectedPotential = SharedMath::inerta_potential(position[i], position0[i], velocity[i], dt, mass[i]);
        // no dt * dt scaling

        ASSERT_DOUBLE_EQ(expectedPotential, actualPotential[i]);
    }
    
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

    potentialBuilder->ResetPotential(numElements);

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<double>(solver->GetIpcUtils()->GetM(), numElements, bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->GetIpcUtils()->GetM(), mass);

    double dt = 0.1;
    dvec3 gravity = dvec3(0, -1.23, 2);

    potentialBuilder->GravityPotential(solver->GetIpcUtils()->GetX(), dt, gravity);

    std::vector<double> actualPotential;
    bm->getData(potentialBuilder->GetPotentialEnergyBuffer(), actualPotential);

    for(int i = 0; i < numElements; i++){
        double expectedPotential = SharedMath::gravity_potential(position[i], gravity, mass[i])
            * dt * dt;

        // note: dt scaling because of the defined energy

        ASSERT_DOUBLE_EQ(expectedPotential, actualPotential[i]);
    }
    
}

TEST_F(PotentialBuilderTest, TestSpringPotential)
{
    int numElements = 1000;
    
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

    potentialBuilder->ResetPotential(numElements);

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    ComputeUtilities::ensureBuffer<spring>(solver->DISTANCE, springs.size(), bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);
    bm->setData(solver->DISTANCE, springs);

    double dt = 0.1;
    double springStiffness = 10.0;
    
    potentialBuilder->SpringPotential(solver->GetIpcUtils()->GetX(), dt, springStiffness);

    std::vector<double> actualPotential;
    bm->getData(potentialBuilder->GetPotentialEnergyBuffer(), actualPotential);

    std::vector<double> expectedPotentials(numElements);
    for(const auto& spr : springs){
        dvec3 s0 = position[spr.a];
        dvec3 s1 = position[spr.b];
        double restLen = spr.dist;

        double springPotential = SharedMath::spring_potential(s0, s1, restLen, springStiffness);

        expectedPotentials[spr.a] += springPotential / 2.0 * dt * dt;
        expectedPotentials[spr.b] += springPotential / 2.0 * dt * dt;
    }

    // todo: important: note: precision creeps in from parallel sums and divisions
    for(int i = 0; i < numElements; i++){
        ASSERT_NEAR(actualPotential[i], expectedPotentials[i], 1e-4) << "Sinlge potential is off";
    }

    double expectedTotalPotential = 0;
    for(const auto& potential : expectedPotentials){
        expectedTotalPotential += potential;
    }

    double gpuTotalPotential = ComputeUtilities::SumDouble(potentialBuilder->GetPotentialEnergyBuffer(), solver->Dispatcher());

    ASSERT_NEAR(expectedTotalPotential, gpuTotalPotential, 1e-4) << "Summed spring potentials mismatch";
    
}

TEST_F(PotentialBuilderTest, TestGroundFieldPotential)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    std::vector<dvec3> position(numElements);
    for(int i = 0; i < numElements; i++){
        position[i] = dvec3(i - numElements / 2.0);
    }

    potentialBuilder->ResetPotential(numElements);

    ComputeUtilities::ensureBuffer<dvec3>(solver->GetIpcUtils()->GetX(), numElements, bm);
    bm->setData(solver->GetIpcUtils()->GetX(), position);

    double dt = 0.1;
    double groundHeight = 0.0;
    double groundStiffness = 10.0;
    potentialBuilder->GroundFieldPotential(solver->GetIpcUtils()->GetX(), dt, groundHeight, groundStiffness);

    std::vector<double> actualPotential;
    bm->getData(potentialBuilder->GetPotentialEnergyBuffer(), actualPotential);

    for(int i = 0; i < numElements; i++){
        double expectedPotential = SharedMath::ground_field(position[i], groundHeight, groundStiffness)
            * dt * dt;

        ASSERT_DOUBLE_EQ(expectedPotential, actualPotential[i]);
    }
    
}

TEST_F(PotentialBuilderTest, TestCombinePotentials)
{
    int numElements = 123;

    ComputeBufferManager* bm = solver->BufferManager();

    const auto& potentialEnergy =
        potentialBuilder->GetPotentialEnergyBuffer();

    const auto& barrierEnergy =
        potentialBuilder->GetBarrierEnergyBuffer();

    std::vector<double> potential(numElements);
    std::vector<double> barrier(numElements);

    for (int i = 0; i < numElements; i++) {
        potential[i] = static_cast<double>(i);
        barrier[i] = static_cast<double>(i * 2);
    }

    ComputeUtilities::ensureBuffer<double>(
        potentialEnergy,
        numElements,
        bm);

    ComputeUtilities::ensureBuffer<double>(
        barrierEnergy,
        numElements,
        bm);

    bm->setData(potentialEnergy, potential);
    bm->setData(barrierEnergy, barrier);

    potentialBuilder->CombinePotentials(numElements);

    std::vector<double> actualCombined;
    bm->getData(
        potentialBuilder->GetCombinedEnergyBuffer(),
        actualCombined);

    ASSERT_EQ(actualCombined.size(),
              static_cast<size_t>(numElements));

    for (int i = 0; i < numElements; i++) {

        double expected = potential[i] + barrier[i];

        ASSERT_DOUBLE_EQ(expected, actualCombined[i])
            << "index: " << i;
    }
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
    

    potentialBuilder->ResetPotential(numTets);

    int numPotentials = bm->NumElements(potentialBuilder->GetPotentialEnergyBuffer());
    int numBarriers = bm->NumElements(potentialBuilder->GetBarrierEnergyBuffer());
    ASSERT_EQ(numPotentials, numTets) << "Here we expect as many potentials as tetrahedrons";
    ASSERT_EQ(numBarriers, numTets) << "Here we expect as many barrier potentials as tetrahedrons";

    std::vector<double> initPotentials;
    bm->getData(potentialBuilder->GetPotentialEnergyBuffer(), initPotentials);
    for(int i = 0; i < numTets; i++){
        ASSERT_EQ(initPotentials[i], 0.0);
    }

    std::vector<double> initBarriers;
    bm->getData(potentialBuilder->GetBarrierEnergyBuffer(), initBarriers);
    for(int i = 0; i < numTets; i++){
        ASSERT_EQ(initBarriers[i], 0.0);
    }

    double dt = 0.1;
    double volumeStiffness = 10.0;
    
    potentialBuilder->VolumePotential(X, TETS, dt, volumeStiffness);

    std::vector<double> actualPotential;
    bm->getData(potentialBuilder->GetPotentialEnergyBuffer(), actualPotential);

    ASSERT_EQ(actualPotential.size(), numTets);

    std::vector<double> expectedPotentials(numTets);
    for(int i = 0; i < numTets; i++){
        const auto& tet = tetras[i];

        dvec3 v0 = position[tet.v0];
        dvec3 v1 = position[tet.v1];
        dvec3 v2 = position[tet.v2];
        dvec3 v3 = position[tet.v3];
        double Vrest = tet.restVolume;

        double volumePotential = SharedMath::volume_potential(v0, v1, v2, v3, Vrest, volumeStiffness);

        expectedPotentials[i] += volumePotential * dt * dt;
    }

    for(int i = 0; i < numTets; i++){
        ASSERT_NEAR(actualPotential[i], expectedPotentials[i], 1e-4) << "Tetrahedron potential is off";
    }

    double expectedTotalPotential = 0;
    for(const auto& potential : expectedPotentials){
        expectedTotalPotential += potential;
    }

    double gpuTotalPotential = ComputeUtilities::SumDouble(potentialBuilder->GetPotentialEnergyBuffer(), solver->Dispatcher());

    ASSERT_NEAR(expectedTotalPotential, gpuTotalPotential, 1e-4) << "Summed tetrahedron potentials mismatch";
    
}