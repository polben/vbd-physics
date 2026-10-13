#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "scalars_math.h"
#include "shared_test.h"
#include "shread_math.h"
#include "simulation_settings.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <memory>
#include <vector>


class IpcUtilsTest : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: important: reverse order of destruction! segfault!

    IpcUtils* utils;

protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        utils = solver->GetIpcUtils();

    }

    void TearDown() override{
        

    }

};

TEST_F(IpcUtilsTest, TestInit)
{
    int numElements = 100;


    ComputeUtilities::ensureBuffer<dvec3>(solver->POSITION, numElements, solver->BufferManager());
    ComputeUtilities::ensureBuffer<particleinfo>(solver->INFO, numElements, solver->BufferManager());
    
    std::vector<dvec3> positions(numElements);
    for(int i = 0; i < numElements; i++){
        positions[i] = dvec3(-1, 1, 69);
    }

    std::vector<particleinfo> infos(numElements);
    for(int i = 0; i < numElements; i++){
        infos[i].SetMass(i);
        infos[i].SetDynamic(true);

        if(i % 2 == 0){
            infos[i].SetDynamic(false);
        }
    }


    solver->BufferManager()->setData(solver->POSITION, positions);
    solver->BufferManager()->setData(solver->INFO, infos);
    
    solver->GetIpcUtils()->InitTimestep(solver->POSITION, solver->INFO);

    std::vector<dvec3> xPositions;
    solver->BufferManager()->getData(utils->GetX(), xPositions);
    
    std::vector<double> masses;
    solver->BufferManager()->getData(utils->GetM(), masses);

    ASSERT_EQ(solver->BufferManager()->NumElements(utils->GetX()), numElements);
    ASSERT_EQ(solver->BufferManager()->NumElements(utils->GetM()), numElements);
    
    for(int i = 0; i < numElements; i++){
        ASSERT_DOUBLE_EQ(xPositions[i].x, positions[i].x);
        ASSERT_DOUBLE_EQ(xPositions[i].y, positions[i].y);
        ASSERT_DOUBLE_EQ(xPositions[i].z, positions[i].z);

        if(i % 2 == 0){
            ASSERT_DOUBLE_EQ(masses[i], SharedMath::kMaxMass);
        }else{
            ASSERT_DOUBLE_EQ(masses[i], i);
        }
    }
    
}

TEST_F(IpcUtilsTest, TestFinishIpc)
{
    int numElements = 100;
    double dt = 0.1;

    ComputeBufferManager* bm = solver->BufferManager();

    ComputeUtilities::ensureBuffer<dvec3>(solver->POSITION, numElements, solver->BufferManager());
    ComputeUtilities::ensureBuffer<dvec3>(solver->VELOCITY, numElements, solver->BufferManager());
    ComputeUtilities::ensureBuffer<dvec3>(utils->GetX(), numElements, solver->BufferManager());
    ComputeUtilities::ensureBuffer<particleinfo>(solver->INFO, numElements, solver->BufferManager());
    
    std::vector<dvec3> positions(numElements);
    std::vector<dvec3> newPositionsIn(numElements);
    std::vector<dvec3> velocities(numElements);
    std::vector<particleinfo> infos(numElements);

    for(int i = 0; i < numElements; i++){
        positions[i] = dvec3(i);
        newPositionsIn[i] = dvec3(i) + dvec3(i) * (i % 2);
        velocities[i] = dvec3(i);
        infos[i] = particleinfo();
        infos[i].SetDynamic(true);
        infos[i].SetMass(1);
    }

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(positions[i], dvec3(i));
    }

    bm->setData(solver->POSITION, positions);
    bm->setData(solver->VELOCITY, velocities);
    bm->setData(utils->GetX(), newPositionsIn);
    bm->setData(solver->INFO, infos);
    
    SimulationSettings settings;
    settings.deltaTime = dt;

    solver->GetIpcUtils()->FinishTimestep(
        solver->POSITION, solver->GetIpcUtils()->GetX(), solver->VELOCITY, solver->INFO, settings);


    std::vector<dvec3> updatedX0;
    solver->BufferManager()->getData(solver->POSITION, updatedX0);

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(updatedX0[i], newPositionsIn[i]);
    }

    std::vector<dvec3> updatedV0;
    solver->BufferManager()->getData(solver->VELOCITY, updatedV0);

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(updatedV0[i], (newPositionsIn[i] - positions[i]) / dt);
    }
    
    
    
}
