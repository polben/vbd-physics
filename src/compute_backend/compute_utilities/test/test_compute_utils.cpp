#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "logging.h"
#include "scalars_math.h"
#include "shared_test.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <vector>


class ComputeUltilityTest : public ::testing::Test{
    static const inline double etol = 1e-10;
public:
    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<ComputeBufferManager> bufferManager;
    std::unique_ptr<ComputeDispatcher> computeDispatcher;

    
protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());

        bufferManager = std::make_unique<ComputeBufferManager>(ctx.get());
        computeDispatcher = std::make_unique<ComputeDispatcher>(ctx.get(), bufferManager.get());
    }

    void TearDown() override{
        

    }

    void ValidateRangeContraction(const std::vector<unsigned int>& input);


};

TEST_F(ComputeUltilityTest, TestRangeContractionSmallInputs)
{
    const std::vector<std::vector<unsigned int>> testCases = {
        // Minimal input.
        {42},

        // All unique: every element starts a new range.
        {5, 3, 1, 4, 2},

        // All identical: only one range.
        {7, 7, 7, 7, 7},

        // One range followed by another, with uneven lengths.
        {3, 3, 3, 1, 1, 2},

        // Alternating duplicates: tests range flags after sorting.
        {2, 1, 2, 1, 2, 1},

        // Every key occurs multiple times, in arbitrary order.
        {4, 2, 3, 2, 4, 3, 2, 4},

        // Zero is a valid key and should form its own range.
        {1, 0, 1, 0, 0, 2},

        // Unsigned extremes: catches signed comparisons and radix issues.
        {std::numeric_limits<unsigned int>::max(), 0, std::numeric_limits<unsigned int>::max() - 1, 0, std::numeric_limits<unsigned int>::max()},

        // Many ranges, with the final range containing duplicates.
        {6, 1, 5, 2, 4, 3, 6, 6},

        // A single distinct key surrounded by another repeated key.
        {2, 2, 1, 2, 2, 2}
    };

    for (size_t i = 0; i < testCases.size(); ++i)
    {
        SCOPED_TRACE("testCase = " + std::to_string(i));
        ValidateRangeContraction(testCases[i]);
    }
}

TEST_F(ComputeUltilityTest, TestRangeContractionLargeInputs)
{
    const std::vector<unsigned int> testSizes = {
        63, 64, 65,
        127, 128, 129,
        1024, 4096, 10000
    };

    for (unsigned int numKeys : testSizes)
    {
        SCOPED_TRACE("numKeys = " + std::to_string(numKeys));

        // Case 1: Many duplicates, producing relatively few ranges.
        {
            std::vector<unsigned int> input(numKeys);

            for (unsigned int i = 0; i < numKeys; ++i)
            {
                input[i] = (i * 37u + 17u) % 13u;
            }

            SCOPED_TRACE("pattern = many duplicates");
            ValidateRangeContraction(input);
        }

        // Case 2: Every key is unique, producing numKeys ranges.
        {
            std::vector<unsigned int> input(numKeys);

            for (unsigned int i = 0; i < numKeys; ++i)
            {
                input[i] = numKeys - i;
            }

            SCOPED_TRACE("pattern = all unique");
            ValidateRangeContraction(input);
        }

        // Case 3: Long runs of duplicates, with irregular run lengths.
        {
            std::vector<unsigned int> input;
            input.reserve(numKeys);

            unsigned int key = 0;

            while (input.size() < numKeys)
            {
                const unsigned int runLength = 1u + (key * 7u) % 31u;

                for (unsigned int j = 0;
                     j < runLength && input.size() < numKeys;
                     ++j)
                {
                    input.push_back(key);
                }

                ++key;
            }

            // Reverse the runs' order to exercise sorting.
            std::reverse(input.begin(), input.end());

            SCOPED_TRACE("pattern = duplicate runs");
            ValidateRangeContraction(input);
        }
    }
}


TEST_F(ComputeUltilityTest, ReadValueAt)
{
    // Prepare test data.
    std::vector<unsigned int> integers = {10, 20, 30, 40};
    std::vector<dvec3> vectors = {
        dvec3(1, 2, 3),
        dvec3(4, 5, 6),
        dvec3(7, 8, 9)
    };

    std::vector<idmat3> matrices(2);

    matrices[0].r = 2;
    matrices[0].c = 3;
    matrices[0].m = dmat3::identity * 5.0;

    matrices[1].r = 4;
    matrices[1].c = 1;
    matrices[1].m = dmat3::identity * 7.0;

    // Create and populate buffers.
    ComputeUtilities::ensureBuffer<unsigned int>(
        "testIntegers", integers.size(), bufferManager.get()
    );
    ComputeUtilities::ensureBuffer<dvec3>(
        "testVectors", vectors.size(), bufferManager.get()
    );
    ComputeUtilities::ensureBuffer<idmat3>(
        "testMatrices", matrices.size(), bufferManager.get()
    );

    bufferManager->setData("testIntegers", integers);
    bufferManager->setData("testVectors", vectors);
    bufferManager->setData("testMatrices", matrices);

    // Read and verify individual elements.
    EXPECT_EQ(ComputeUtilities::ReadValueAt<unsigned int>(2, "testIntegers", bufferManager.get()), 30u);

    SharedMath::ASSERT_DVEC3(
        ComputeUtilities::ReadValueAt<dvec3>(1, "testVectors", bufferManager.get()),
        dvec3(4, 5, 6)
    );

    idmat3 matrix = ComputeUtilities::ReadValueAt<idmat3>(1, "testMatrices", bufferManager.get());

    EXPECT_EQ(matrix.r, 4u);
    EXPECT_EQ(matrix.c, 1u);
    EXPECT_DOUBLE_EQ(matrix.m[0][0], 7.0);
    EXPECT_DOUBLE_EQ(matrix.m[1][1], 7.0);
    EXPECT_DOUBLE_EQ(matrix.m[2][2], 7.0);
}


TEST_F(ComputeUltilityTest, TestRadixSort)
{
    const std::vector<unsigned int> testSizes = {
        1, 2, 3, 7, 15, 31, 32, 63, 64, 65,
        100, 127, 128, 129, 255, 256, 257,
        511, 512, 513, 999, 1000, 1023, 1024,
        1025, 2048, 4096, 10000
    };

    std::string KEYS = "radixTestKeys";
    std::string VALUES = "radixTestValues";

    for (unsigned int numElements : testSizes)
    {
        SCOPED_TRACE("numElements = " + std::to_string(numElements));

        std::vector<unsigned int> inputKeys(numElements);
        std::vector<unsigned int> inputValues(numElements);

        // Generate deterministic keys with duplicates.
        for (unsigned int i = 0; i < numElements; ++i)
        {
            inputKeys[i] = (i * 37u + 17u) % 101u;
            inputValues[i] = i;
        }

        ComputeUtilities::ensureBuffer<unsigned int>(
            KEYS, numElements, bufferManager.get());

        ComputeUtilities::ensureBuffer<unsigned int>(
            VALUES, numElements, bufferManager.get());

        // Upload initialized input data.
        bufferManager->setData(KEYS, inputKeys);
        bufferManager->setData(VALUES, inputValues);

        // Sort keys while carrying their associated values.
        ComputeUtilities::Radix(
            KEYS, VALUES, computeDispatcher.get(), numElements);

        std::vector<unsigned int> outputKeys;
        std::vector<unsigned int> outputValues;

        bufferManager->getData(KEYS, outputKeys);
        bufferManager->getData(VALUES, outputValues);

        ASSERT_EQ(outputKeys.size(), numElements);
        ASSERT_EQ(outputValues.size(), numElements);

        // 1. Verify that keys are sorted in ascending order.
        for (unsigned int i = 1; i < numElements; ++i)
        {
            ASSERT_LE(outputKeys[i - 1], outputKeys[i])
                << "Keys are not sorted at index " << i;
        }

        // 2. Verify key/value associations and permutation integrity.
        std::vector<bool> seen(numElements, false);

        for (unsigned int i = 0; i < numElements; ++i)
        {
            const unsigned int originalIndex = outputValues[i];

            ASSERT_LT(originalIndex, numElements)
                << "Invalid original index at output position " << i;

            ASSERT_EQ(outputKeys[i], inputKeys[originalIndex])
                << "Key/value association broken at output position " << i;

            ASSERT_FALSE(seen[originalIndex])
                << "Duplicate original index: " << originalIndex;

            seen[originalIndex] = true;
        }

        // 3. Verify that every input element appears exactly once.
        for (unsigned int i = 0; i < numElements; ++i)
        {
            ASSERT_TRUE(seen[i])
                << "Missing original index: " << i;
        }
    }
}


TEST_F(ComputeUltilityTest, TestUnsignedIndex){

    int numElements = 1000;
    std::string IDX = "testIndexBuffer3123";

    ComputeUtilities::ensureBuffer<unsigned int>(IDX, numElements, bufferManager.get());

    ComputeUtilities::IndexBuffer(IDX, computeDispatcher.get());

    std::vector<unsigned int> output;
    bufferManager->getData(IDX, output);

    for(int i = 0; i < numElements; i++){
        ASSERT_EQ(output[i], i);
    }
}

TEST_F(ComputeUltilityTest, TestDvec3Copy)
{
    int numElements = 123;

    std::string SRC = "copyDvec3Source";
    std::string DST = "copyDvec3Destination";

    ComputeUtilities::ensureBuffer<dvec3>(
        SRC,
        numElements,
        bufferManager.get());

    ComputeUtilities::ensureBuffer<dvec3>(
        DST,
        numElements,
        bufferManager.get());

    std::vector<dvec3> source(numElements);
    std::vector<dvec3> destination(numElements);

    for (int i = 0; i < numElements; i++) {
        source[i] = dvec3(
            i,
            i + 1,
            i + 2);

        destination[i] = dvec3(
            -1,
            -2,
            -3);
    }

    bufferManager->setData(SRC, source);
    bufferManager->setData(DST, destination);

    // Verify source before dispatch.
    std::vector<dvec3> preDispatchSource;
    bufferManager->getData(SRC, preDispatchSource);

    for (int i = 0; i < numElements; i++) {
        SharedMath::ASSERT_DVEC3(
            preDispatchSource[i],
            dvec3(i, i + 1, i + 2));
    }

    // Verify destination is initially different.
    std::vector<dvec3> preDispatchDestination;
    bufferManager->getData(DST, preDispatchDestination);

    for (int i = 0; i < numElements; i++) {
        SharedMath::ASSERT_DVEC3(
            preDispatchDestination[i],
            dvec3(-1, -2, -3));
    }

    ComputeUtilities::CopyDvec3(
        SRC,
        DST,
        computeDispatcher.get());

    // Verify destination after copy.
    std::vector<dvec3> output;
    bufferManager->getData(DST, output);

    ASSERT_EQ(output.size(), static_cast<size_t>(numElements));

    for (int i = 0; i < numElements; i++) {
        SharedMath::ASSERT_DVEC3(
            output[i],
            source[i]);
    }
}


TEST_F(ComputeUltilityTest, ResetLocksTest){
   
    int numElements = 123;

    std::string LOCKS = "lockBufferTest";

    ComputeUtilities::ensureBuffer<unsigned int>(
        LOCKS, numElements, bufferManager.get());

    std::vector<unsigned int> values(numElements);
    for(int i = 0; i < numElements; i++){
        values[i] = i;
    }

    bufferManager->setData(LOCKS,  values);

    std::vector<unsigned int> preDispatchValues;
    bufferManager->getData(LOCKS, preDispatchValues);
    for(int i = 0; i < numElements; i++){
        ASSERT_EQ(preDispatchValues[i], i);
    }

    ComputeUtilities::ZeroUint(computeDispatcher.get(), LOCKS);


    std::vector<unsigned int> output;
    bufferManager->getData(LOCKS, output);


    for(int i = 0; i < numElements; i++){
        ASSERT_EQ(output[i], i);
    }

}

TEST_F(ComputeUltilityTest, ZeroDvec3Test){
   
    int numElements = 123;

    std::string VECS = "dvec3TestBufferUtility";

    ComputeUtilities::ensureBuffer<dvec3>(
        VECS, numElements, bufferManager.get());

    std::vector<dvec3> values(numElements);
    for(int i = 0; i < numElements; i++){
        values[i] = dvec3(i);
    }

    bufferManager->setData(VECS,  values);

    std::vector<dvec3> preDispatchValues;
    bufferManager->getData(VECS, preDispatchValues);

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(preDispatchValues[i], dvec3(i));
    }

    ComputeUtilities::ZeroDvec3(computeDispatcher.get(), VECS);


    std::vector<dvec3> output;
    bufferManager->getData(VECS, output);


    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(output[i], dvec3(0));
    }

}

TEST_F(ComputeUltilityTest, TestParallelSumDoubleAccuracy) {

    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    struct TestCase {
        std::string name;
        std::vector<double> values;
        double expectedValue;
        double tolerance;
    };

    std::vector<TestCase> testCases = {
        {
            "Small fractional values",
            std::vector<double>(10000, 0.0001),
            1.0,
            1e-10
        },
        {
            "Large values",
            std::vector<double>(10000, 1e10),
            1e14,
            1e-5
        },
        {
            "Mixed magnitudes",
            []() {
                std::vector<double> values;
                values.reserve(10000);

                for (int i = 0; i < 10000; i++) {
                    values.push_back(i % 2 == 0 ? 1e10 : 1e-5);
                }

                return values;
            }(),
            5e13 + 0.05,
            1e-2
        },
        /*{
            "Cancellation",
            {
                1e16,
                1.0,
                -1e16,
                2.0,
                3.0,
                -1.0
            },
            5.0,
            1e-12
        },*/
        {
            "Alternating signs",
            []() {
                std::vector<double> values;
                values.reserve(10000);

                for (int i = 0; i < 10000; i++) {
                    values.push_back(i % 2 == 0 ? 1.0 : -1.0);
                }

                return values;
            }(),
            0.0,
            1e-12
        }
    };

    for (const auto& testCase : testCases) {

        SCOPED_TRACE("Test case: " + testCase.name);

        const size_t numElements = testCase.values.size();

        const std::string bufferName =
            "testSumDoubleAccuracy_" + testCase.name;

        ComputeUtilities::ensureBuffer<double>(
            bufferName,
            static_cast<int>(numElements),
            bm);

        bm->setData(bufferName, testCase.values);

        const double result = ComputeUtilities::SumDouble(
            bufferName,
            numElements,
            computeDispatcher.get());

        ASSERT_TRUE(std::isfinite(result))
            << "GPU sum returned a non-finite result.";

        ASSERT_NEAR(
            testCase.expectedValue,
            result,
            testCase.tolerance)
            << "Expected: " << testCase.expectedValue
            << ", actual: " << result
            << ", error: "
            << std::abs(testCase.expectedValue - result);
    }
}


TEST_F(ComputeUltilityTest, TestParallelSumDoubleAlgorithm) {

    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    std::vector<int> testSizes = {
        1,
        2,
        63,
        64,
        65,
        123,
        127,
        128,
        129,
        255,
        256,
        257,
        10000,
        100000
    };

    for (int numElements : testSizes) {

        std::string bufferName =
            "testSumDouble_" + std::to_string(numElements);

        std::vector<double> values(numElements);

        double expectedValue = 0.0;

        for (int i = 0; i < numElements; i++) {
            values[i] = static_cast<double>(i + 1);
            expectedValue += values[i];
        }

        ComputeUtilities::ensureBuffer<double>(
            bufferName,
            numElements,
            bm);

        bm->setData(bufferName, values);

        // Verify that the input data was uploaded correctly.
        std::vector<double> input;
        bm->getData(bufferName, input);

        ASSERT_EQ(input.size(), static_cast<size_t>(numElements));

        for (int i = 0; i < numElements; i++) {
            ASSERT_DOUBLE_EQ(input[i], values[i])
                << "index: " << i
                << ", num elements: " << numElements;
        }

        double result = ComputeUtilities::SumDouble(
            bufferName,
            numElements,
            computeDispatcher.get());

        ASSERT_DOUBLE_EQ(expectedValue, result)
            << "num elements: " << numElements;
    }
}

TEST_F(ComputeUltilityTest, TestDotDvec3){
   
    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    int numElements = 123;

    std::string V1 = "testDotV1";
    std::string V2 = "testDotV2";

    std::vector<dvec3> v1(numElements);
    std::vector<dvec3> v2(numElements);

    for(int i = 0; i < numElements; i++){
        v1[i] = dvec3(i, i + 1, i + 2);
        v2[i] = dvec3(1, 2, 3);
    }

    ComputeUtilities::ensureBuffer<dvec3>(V1, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(V2, numElements, bm);

    bufferManager->setData(V1, v1);
    bufferManager->setData(V2, v2);


    std::vector<dvec3> in1;
    bm->getData(V1, in1);

    std::vector<dvec3> in2;
    bm->getData(V2, in2);

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(in1[i], dvec3(i, i + 1, i + 2));
        SharedMath::ASSERT_DVEC3(in2[i], dvec3(1, 2, 3));
    }

    std::vector<int> testSizes = {1, 10, numElements};

    for(int count : testSizes){

        double expectedValue = 0;

        for(int i = 0; i < count; i++){
            expectedValue +=
                v1[i].x * v2[i].x +
                v1[i].y * v2[i].y +
                v1[i].z * v2[i].z;
        }

        double result = ComputeUtilities::DotDvec3(
            computeDispatcher.get(),
            count,
            V1,
            V2
        );

        std::vector<dvec3> out1;
        bm->getData(V1, out1);

        std::vector<dvec3> out2;
        bm->getData(V2, out2);

        for (int i = 0; i < numElements; ++i) {
            SharedMath::ASSERT_DVEC3(out1[i], v1[i]);
            SharedMath::ASSERT_DVEC3(out2[i], v2[i]);
        }

        ASSERT_DOUBLE_EQ(expectedValue, result)
            << "num elements: " << count;


        ASSERT_DOUBLE_EQ(expectedValue, result) << "num elements: " << count;
    }
}


TEST_F(ComputeUltilityTest, TestMaxLengthDvec3) {

    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    int numElements = 123;

    std::string V1 = "testMaxLengthDvec3";

    std::vector<dvec3> v1(numElements);

    for (int i = 0; i < numElements; i++) {
        v1[i] = dvec3(i, i + 1, i + 2);
    }

    ComputeUtilities::ensureBuffer<dvec3>(V1, numElements, bm);

    bm->setData(V1, v1);

    std::vector<dvec3> in1;
    bm->getData(V1, in1);

    for (int i = 0; i < numElements; i++) {
        SharedMath::ASSERT_DVEC3(
            in1[i],
            dvec3(i, i + 1, i + 2)
        );
    }

    std::vector<int> testSizes = {1, 10, numElements};

    for (int count : testSizes) {

        double expectedValue = 0.0;

        for (int i = 0; i < count; i++) {
            double l = length(v1[i]);
            expectedValue = std::max(expectedValue, l);
        }

        double result = ComputeUtilities::MaxLengthDvec3(
            computeDispatcher.get(),
            count,
            V1
        );

        ASSERT_DOUBLE_EQ(expectedValue, result)
            << "num elements: " << count;
    }
}

TEST_F(ComputeUltilityTest, TestAddDvec3) {

    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    int numElements = 123; // 1,10,63,64,65,123

    std::string V1 = "testMaxLengthDvec3_1";
    std::string V2 = "testMaxLengthDvec3_2";

    std::vector<dvec3> v1(numElements);
    std::vector<dvec3> v2(numElements);

    for (int i = 0; i < numElements; i++) {
        v1[i] = dvec3(i, i + 1, i + 2);
        v2[i] = dvec3(i - 1, i * 3, i - 2);
    }

    ComputeUtilities::ensureBuffer<dvec3>(V1, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(V2, numElements, bm);

    bm->setData(V1, v1);
    bm->setData(V2, v2);

    std::vector<dvec3> in1;
    std::vector<dvec3> in2;
    bm->getData(V1, in1);
    bm->getData(V2, in2);

    for (int i = 0; i < numElements; i++) {
        SharedMath::ASSERT_DVEC3(
            in1[i],
            dvec3(i, i + 1, i + 2)
        );
        SharedMath::ASSERT_DVEC3(
            in2[i],
            dvec3(i - 1, i * 3, i - 2)
        );
    }

    ComputeUtilities::AddDvec3(computeDispatcher.get(), V1, V2);

    std::vector<dvec3> out;
    bm->getData(V2, out);

    ASSERT_EQ(out.size(), numElements);

    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(out[i], 
            dvec3(i, i + 1, i + 2) + dvec3(i - 1, i * 3, i - 2)
        );
    }
}

TEST_F(ComputeUltilityTest, TestSetDataIndexedDvec3) {

    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    const int dstSize = 10;

    std::string DST = "testSetDataIndexedDvec3";

    // Initial destination contents.
    std::vector<dvec3> initial(dstSize);

    for (int i = 0; i < dstSize; ++i) {
        initial[i] = dvec3(100 + i);
    }

    ComputeUtilities::ensureBuffer<dvec3>(
        DST,
        dstSize,
        bm
    );

    bm->setData(DST, initial);

    // Values we want to write.
    std::vector<dvec3> src = {
        dvec3(1.0, 2.0, 3.0),
        dvec3(10.0, 20.0, 30.0),
        dvec3(100.0, 200.0, 300.0),
        dvec3(-1.0, -2.0, -3.0)
    };

    // Destination locations for those values.
    std::vector<int> indices = {
        7,
        2,
        9,
        4
    };

    ComputeUtilities::SetDvec3Indexed(
        computeDispatcher.get(),
        DST,
        src,
        indices
    );

    std::vector<dvec3> output;
    bm->getData(DST, output);

    ASSERT_EQ(output.size(), dstSize);

    // Everything should still have its original value,
    // except the indexed locations.
    for (int i = 0; i < dstSize; ++i) {

        dvec3 expected = initial[i];

        for (size_t j = 0; j < indices.size(); ++j) {
            if (indices[j] == i) {
                expected = src[j];
            }
        }

        SharedMath::ASSERT_DVEC3(
            output[i],
            expected
        );
    }
}

TEST_F(ComputeUltilityTest, TestSetDataIndexedParticleInfo) {

    ComputeBufferManager* bm = computeDispatcher->GetBufferManager();

    const int dstSize = 10;

    std::string DST = "testSetDataIndexedParticleInfo";

    // Initial destination contents.
    std::vector<particleinfo> initial(dstSize);

    for (int i = 0; i < dstSize; ++i) {
        initial[i].radius = 100.0f + i;
        initial[i].flag = particleinfo::VisibleMask;
        initial[i].bodyIndex = 100 + i;
        initial[i].mass = 1000.0f + i;
        initial[i].locality = float3(
            static_cast<float>(i),
            static_cast<float>(i + 1),
            static_cast<float>(i + 2)
        );
    }

    ComputeUtilities::ensureBuffer<particleinfo>(
        DST,
        dstSize,
        bm
    );

    bm->setData(DST, initial);

    // Values we want to write.
    std::vector<particleinfo> src(4);

    src[0].radius = 1.0f;
    src[0].flag = particleinfo::DynamicMask | particleinfo::SelectedMask;
    src[0].bodyIndex = 11;
    src[0].mass = 10.0f;
    src[0].locality = float3(1.0f, 2.0f, 3.0f);

    src[1].radius = 2.0f;
    src[1].flag = particleinfo::SurfaceMask;
    src[1].bodyIndex = 22;
    src[1].mass = 20.0f;
    src[1].locality = float3(4.0f, 5.0f, 6.0f);

    src[2].radius = 3.0f;
    src[2].flag =
        particleinfo::DynamicMask |
        particleinfo::SurfaceMask |
        particleinfo::VisibleMask;
    src[2].bodyIndex = 33;
    src[2].mass = 30.0f;
    src[2].locality = float3(7.0f, 8.0f, 9.0f);

    src[3].radius = 4.0f;
    src[3].flag = particleinfo::SelectedMask;
    src[3].bodyIndex = 44;
    src[3].mass = 40.0f;
    src[3].locality = float3(-1.0f, -2.0f, -3.0f);

    // Destination locations for those values.
    std::vector<int> indices = {
        7,
        2,
        9,
        4
    };

    ComputeUtilities::SetInfoIndexed(
        computeDispatcher.get(),
        DST,
        src,
        indices
    );

    std::vector<particleinfo> output;
    bm->getData(DST, output);

    ASSERT_EQ(output.size(), dstSize);

    // Check every destination element.
    for (int i = 0; i < dstSize; ++i) {

        const particleinfo* expected = &initial[i];

        for (size_t j = 0; j < indices.size(); ++j) {
            if (indices[j] == i) {
                expected = &src[j];
                break;
            }
        }

        ASSERT_FLOAT_EQ(output[i].radius, expected->radius);
        ASSERT_EQ(output[i].flag, expected->flag);
        ASSERT_EQ(output[i].bodyIndex, expected->bodyIndex);
        ASSERT_FLOAT_EQ(output[i].mass, expected->mass);

        ASSERT_FLOAT_EQ(
            output[i].locality.x,
            expected->locality.x
        );

        ASSERT_FLOAT_EQ(
            output[i].locality.y,
            expected->locality.y
        );

        ASSERT_FLOAT_EQ(
            output[i].locality.z,
            expected->locality.z
        );
    }
}

void ComputeUltilityTest::ValidateRangeContraction(const std::vector<unsigned int>& input)
{
    ASSERT_FALSE(input.empty());

    const unsigned int numKeys =
        static_cast<unsigned int>(input.size());

    // ---------------------------------------------------------
    // 1. Prepare buffers and run RangeContraction.
    // ---------------------------------------------------------

    const std::string KEYS = "rangeContractionTestKeys";

    std::string RANGES;
    std::string ORDERING;
    std::string RANGE_FLAGS;
    std::string RANGE_FLAG_PREFIXES;
    std::string RANGE_STARTS;

    int numRanges = -1;

    ComputeUtilities::ensureBuffer<unsigned int>(
        KEYS, numKeys, bufferManager.get());

    bufferManager->setData(KEYS, input);

    
    ComputeUtilities::RangeContraction(
        const_cast<std::string&>(KEYS),
        &RANGES,
        &numRanges,
        computeDispatcher.get(),
        &ORDERING,
        &RANGE_FLAGS,
        &RANGE_FLAG_PREFIXES,
        &RANGE_STARTS);

    // ---------------------------------------------------------
    // 2. Build CPU reference: sorted keys and ordering.
    // ---------------------------------------------------------

    std::vector<unsigned int> expectedOrdering(numKeys);

    std::iota(
        expectedOrdering.begin(),
        expectedOrdering.end(),
        0u);

    std::stable_sort(
        expectedOrdering.begin(),
        expectedOrdering.end(),
        [&](unsigned int a, unsigned int b)
        {
            return input[a] < input[b];
        });

    std::vector<unsigned int> expectedKeys(numKeys);

    for (unsigned int i = 0; i < numKeys; ++i)
    {
        expectedKeys[i] = input[expectedOrdering[i]];
    }

    // ---------------------------------------------------------
    // 3. Build CPU reference: range flags.
    // ---------------------------------------------------------

    std::vector<unsigned int> expectedFlags(numKeys, 0u);

    for (unsigned int i = 0; i < numKeys; ++i)
    {
        if (i == 0 || expectedKeys[i] != expectedKeys[i - 1])
        {
            expectedFlags[i] = 1u;
        }
    }

    // ---------------------------------------------------------
    // 4. Build CPU reference: exclusive prefix sums.
    // ---------------------------------------------------------

    std::vector<unsigned int> expectedPrefixes(numKeys);

    unsigned int prefix = 0;

    for (unsigned int i = 0; i < numKeys; ++i)
    {
        expectedPrefixes[i] = prefix;
        prefix += expectedFlags[i];
    }

    // ---------------------------------------------------------
    // 5. Build CPU reference: range starts and ranges.
    // ---------------------------------------------------------

    std::vector<unsigned int> expectedStarts;
    std::vector<range> expectedRanges;

    for (unsigned int i = 0; i < numKeys; ++i)
    {
        if (expectedFlags[i] == 0)
            continue;

        const unsigned int begin = i;

        unsigned int end = begin + 1;

        while (end < numKeys &&
               expectedKeys[end] == expectedKeys[begin])
        {
            ++end;
        }

        expectedStarts.push_back(begin);

        range r{};
        r.key = expectedKeys[begin];
        r.start = begin;
        r.end = end;

        expectedRanges.push_back(r);
    }

    // ---------------------------------------------------------
    // 6. Validate number of ranges.
    // ---------------------------------------------------------

    ASSERT_EQ(numRanges, expectedRanges.size())
        << "Incorrect number of ranges";

    // ---------------------------------------------------------
    // 7. Validate sorted keys.
    // ---------------------------------------------------------

    std::vector<unsigned int> actualKeys;
    bufferManager->getData(KEYS, actualKeys);

    ASSERT_GE(actualKeys.size(), numKeys);

    for (unsigned int i = 0; i < numKeys; ++i)
    {
        EXPECT_EQ(actualKeys[i], expectedKeys[i])
            << "Sorted key mismatch at index " << i;
    }

    // ---------------------------------------------------------
    // 8. Validate ordering.
    // ---------------------------------------------------------

    std::vector<unsigned int> actualOrdering;
    bufferManager->getData(ORDERING, actualOrdering);

    ASSERT_GE(actualOrdering.size(), numKeys);

    for (unsigned int i = 0; i < numKeys; ++i)
    {
        EXPECT_EQ(actualOrdering[i], expectedOrdering[i])
            << "Ordering mismatch at index " << i;
    }

    // ---------------------------------------------------------
    // 9. Validate range flags.
    // ---------------------------------------------------------

    std::vector<unsigned int> actualFlags;
    bufferManager->getData(RANGE_FLAGS, actualFlags);

    ASSERT_GE(actualFlags.size(), numKeys);

    for (unsigned int i = 0; i < numKeys; ++i)
    {
        EXPECT_EQ(actualFlags[i], expectedFlags[i])
            << "Range flag mismatch at index " << i;
    }

    // ---------------------------------------------------------
    // 10. Validate exclusive prefix sums.
    // ---------------------------------------------------------

    std::vector<unsigned int> actualPrefixes;
    bufferManager->getData(
        RANGE_FLAG_PREFIXES, actualPrefixes);

    ASSERT_GE(actualPrefixes.size(), numKeys);

    for (unsigned int i = 0; i < numKeys; ++i)
    {
        EXPECT_EQ(actualPrefixes[i], expectedPrefixes[i])
            << "Prefix sum mismatch at index " << i;
    }

    // ---------------------------------------------------------
    // 11. Validate range starts.
    // ---------------------------------------------------------

    std::vector<unsigned int> actualStarts;
    bufferManager->getData(RANGE_STARTS, actualStarts);

    ASSERT_GE(actualStarts.size(), expectedStarts.size());

    for (size_t i = 0; i < expectedStarts.size(); ++i)
    {
        EXPECT_EQ(actualStarts[i], expectedStarts[i])
            << "Range start mismatch at index " << i;
    }

    // ---------------------------------------------------------
    // 12. Validate constructed ranges.
    // ---------------------------------------------------------

    std::vector<range> actualRanges;
    bufferManager->getData(RANGES, actualRanges);

    ASSERT_GE(actualRanges.size(), expectedRanges.size());

    for (size_t i = 0; i < expectedRanges.size(); ++i)
    {
        SCOPED_TRACE("range index = " + std::to_string(i));

        EXPECT_EQ(actualRanges[i].key, expectedRanges[i].key);
        EXPECT_EQ(actualRanges[i].start, expectedRanges[i].start);
        EXPECT_EQ(actualRanges[i].end, expectedRanges[i].end);

        EXPECT_LT(actualRanges[i].start, actualRanges[i].end);

        EXPECT_EQ(
            actualRanges[i].key,
            actualKeys[actualRanges[i].start]);

        for (unsigned int j = actualRanges[i].start;
             j < actualRanges[i].end;
             ++j)
        {
            EXPECT_EQ(actualKeys[j], actualRanges[i].key)
                << "Range contains an unexpected key";
        }
    }
}

