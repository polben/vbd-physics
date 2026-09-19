#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "scalars_math.h"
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
        ASSERT_DOUBLE_EQ(masses[i], i);
    }
    
}
