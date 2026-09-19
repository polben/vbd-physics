#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "potential_builder.h"
#include "scalars_math.h"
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

TEST_F(PotentialBuilderTest, TestGravitationalPotential)
{

    

    
    
}

TEST_F(PotentialBuilderTest, InertalPotential)
{
    int numElements = 100;


    
    
}
