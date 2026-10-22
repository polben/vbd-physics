#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "hessian_module.h"
#include "ipc_second_derivatives.h"
#include "ipc_solver.h"
#include "shared_test.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <vector>


class TestHessianModule : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: important: reverse order of destruction! segfault!

    HessianModule* hmodule;

protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        hmodule = solver->GrabHessianModule();

    }

    void TearDown() override{
        

    }

};
