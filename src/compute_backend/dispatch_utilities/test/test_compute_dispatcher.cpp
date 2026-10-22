#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "test_context.h"

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

TEST(ComputeDispatcherTest, TestUniformControlledAssignment)
{
    auto app = std::make_unique<Application>();
    auto context = std::make_unique<TestContext>(app.get());

    auto bufferManager =
        std::make_unique<ComputeBufferManager>(context.get());

    auto dispatcher =
        std::make_unique<ComputeDispatcher>(
            context.get(),
            bufferManager.get()
        );

    constexpr unsigned int elementCount = 200;
    constexpr double inputValue = 5.0;

    const std::string outputBufferName = "UniformBranchOutput";

    ComputeUtilities::ensureBuffer<double>(
        outputBufferName,
        elementCount,
        bufferManager.get()
    );

    std::vector<double> outputValues;

    // Test 1: The conditional branch is enabled.
    {
        DispatchConfig config(elementCount);

        config.Buffer(outputBufferName);
        config.Uniform("elementCount", (unsigned int)elementCount);
        config.Uniform("branchEnabled", (unsigned int)1u);
        config.Uniform("inputValue", (double)inputValue);

        dispatcher->Dispatch("test_uniform_branch.comp", config);

        bufferManager->getData(outputBufferName, outputValues);

        ASSERT_EQ(outputValues.size(), elementCount);

        for (unsigned int index = 0; index < elementCount; ++index) {
            EXPECT_DOUBLE_EQ(outputValues[index], 6.0)
                << "Unexpected result at index " << index;
        }
    }

    // Test 2: The conditional branch is disabled.
    {
        DispatchConfig config(elementCount);

        config.Buffer(outputBufferName);
        config.Uniform("elementCount", (unsigned int)elementCount);
        config.Uniform("branchEnabled", (unsigned int)0u);
        config.Uniform("inputValue", (double)inputValue);

        dispatcher->Dispatch("test_uniform_branch.comp", config);

        bufferManager->getData(outputBufferName, outputValues);

        ASSERT_EQ(outputValues.size(), elementCount);

        for (unsigned int index = 0; index < elementCount; ++index) {
            EXPECT_DOUBLE_EQ(outputValues[index], 1.0)
                << "Unexpected result at index " << index;
        }
    }
}

TEST(ComputeDispatcherTest, TestMatrixUniformControlledAssignment)
{
    auto app = std::make_unique<Application>();
    auto context = std::make_unique<TestContext>(app.get());

    auto bufferManager =
        std::make_unique<ComputeBufferManager>(context.get());

    auto dispatcher =
        std::make_unique<ComputeDispatcher>(
            context.get(),
            bufferManager.get()
        );

    constexpr unsigned int elementCount = 200;
    constexpr double inputValue = 5.0;

    const std::string outputBufferName = "MatrixUniformBranchOutput";

    ComputeUtilities::ensureBuffer<dmat3>(
        outputBufferName,
        elementCount,
        bufferManager.get()
    );

    std::vector<dmat3> outputValues;

    // Test 1: Conditional branch enabled.
    {
        DispatchConfig config(elementCount);

        config.Buffer(outputBufferName);
        config.Uniform("elementCount", (unsigned int)elementCount);
        config.Uniform("branchEnabled", 1u);
        config.Uniform("inputValue", inputValue);

        dispatcher->Dispatch("test_matrix_uniform_branch.comp", config);

        bufferManager->getData(outputBufferName, outputValues);

        ASSERT_EQ(outputValues.size(), elementCount);

        for (unsigned int index = 0; index < elementCount; ++index) {
            for (int column = 0; column < 3; ++column) {
                for (int row = 0; row < 3; ++row) {
                    const double expected =
                        (row == column ? 1.0 : 0.0)
                        + (row == 1 && column == 1 ? inputValue : 0.0);

                    EXPECT_DOUBLE_EQ(
                        outputValues[index][column][row],
                        expected
                    ) << "Index: " << index
                      << ", row: " << row
                      << ", column: " << column;
                }
            }
        }
    }

    // Test 2: Conditional branch disabled.
    {
        DispatchConfig config(elementCount);

        config.Buffer(outputBufferName);
        config.Uniform("elementCount", (unsigned int)elementCount);
        config.Uniform("branchEnabled", 0u);
        config.Uniform("inputValue", inputValue);

        dispatcher->Dispatch("test_matrix_uniform_branch.comp", config);

        bufferManager->getData(outputBufferName, outputValues);

        ASSERT_EQ(outputValues.size(), elementCount);

        for (unsigned int index = 0; index < elementCount; ++index) {
            for (int column = 0; column < 3; ++column) {
                for (int row = 0; row < 3; ++row) {
                    const double expected =
                        row == column ? 1.0 : 0.0;

                    EXPECT_DOUBLE_EQ(
                        outputValues[index][column][row],
                        expected
                    ) << "Index: " << index
                      << ", row: " << row
                      << ", column: " << column;
                }
            }
        }
    }
}


TEST(ComputeDispatcherTest, TestMatrixUniformControlledAssignmentFunction)
{
    auto app = std::make_unique<Application>();
    auto context = std::make_unique<TestContext>(app.get());
    auto bufferManager =
        std::make_unique<ComputeBufferManager>(context.get());
    auto dispatcher =
        std::make_unique<ComputeDispatcher>(
            context.get(),
            bufferManager.get()
        );

    constexpr unsigned int elementCount = 2;
    constexpr double inputValue = 5.0;

    const std::string outputBufferName = "MatrixFunctionOutput";

    ComputeUtilities::ensureBuffer<dmat3>(
        outputBufferName,
        elementCount,
        bufferManager.get()
    );

    std::vector<dmat3> outputValues;

    DispatchConfig config(elementCount);
    config.Buffer(outputBufferName);
    config.Uniform("elementCount", elementCount);
    config.Uniform("branchEnabled", 1u);
    config.Uniform("inputValue", inputValue);

    dispatcher->Dispatch("test_matrix_function_branch.comp", config);

    bufferManager->getData(outputBufferName, outputValues);

    ASSERT_EQ(outputValues.size(), elementCount);

    for (unsigned int index = 0; index < elementCount; ++index) {
        for (int column = 0; column < 3; ++column) {
            for (int row = 0; row < 3; ++row) {
                const double expected =
                    (row == column) ? inputValue : 0.0;

                EXPECT_DOUBLE_EQ(
                    outputValues[index][column][row],
                    expected
                ) << "Index: " << index
                  << ", row: " << row
                  << ", column: " << column;
            }
        }
    }
}
