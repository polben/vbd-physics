#include "app.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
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