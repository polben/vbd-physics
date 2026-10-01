#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "ipc_potentials.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "scalars_math.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <memory>
#include <vector>


class ComputeLinerTest : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<IpcSolver> solver; // todo: important: reverse order of destruction! segfault!

    ComputeDispatcher* dispatcher;

protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        dispatcher = solver->Dispatcher();

    }

    void TearDown() override{
        

    }

};

/*
TEST_F(ComputeLinerTest, TestLinkage)
{
    int numElements = 100;

    ComputeBufferManager* bm = solver->BufferManager();

    std::string TEST_BUFFER = "linkTestBuffer";

    ComputeUtilities::ensureBuffer<dvec3>(TEST_BUFFER, numElements, bm);
    std::vector<dvec3> input(numElements);
    for(int i = 0; i < numElements; i++){
        input[i] = dvec3(i);
    }

    bm->setData(TEST_BUFFER, input);

    DispatchConfig testSharedLinkConfig(numElements);
    testSharedLinkConfig.Buffer(TEST_BUFFER);
    testSharedLinkConfig.Buffer(TEST_BUFFER);
    testSharedLinkConfig.Uniform("numElements", (unsigned int)numElements);
    dispatcher->Dispatch("test_auto_link.comp", testSharedLinkConfig);

    std::vector<dvec3> output;
    bm->getData(TEST_BUFFER, output);

    ASSERT_EQ(output.size(), numElements);

    for(int i = 0; i < numElements; i++){
        dvec3 inD = input[i];
        double iv = double(i);

        dvec3 expected = SharedMath::TestTokenDvec3(inD, i);
        dvec3 actual = output[i];

        ASSERT_DOUBLE_EQ(expected.x, actual.x);
        ASSERT_DOUBLE_EQ(expected.y, actual.y);
        ASSERT_DOUBLE_EQ(expected.z, actual.z);
    }

}
*/