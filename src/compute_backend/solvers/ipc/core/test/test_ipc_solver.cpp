#include "app.h"
#include "ipc_solver.h"
#include "shared_test.h"
#include "simulation_settings.h"
#include "test_context.h"
#include <gtest/gtest.h>


class TestIpcSolver : public ::testing::Test{
public:
    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: there might be a way to skip analytical derivatives, and do finite difference more accurately by sclaing the functions, operators, or adapting h

private:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

    }

    void TearDown() override{

    }
};


TEST_F(TestIpcSolver, TestDefaultGravity){
    SimulationSettings stepSettings;

    SharedMath::ASSERT_DVEC3(stepSettings.gravity, dvec3(0, -9.81, 0));
}