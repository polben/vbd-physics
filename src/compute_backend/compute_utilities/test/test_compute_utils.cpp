#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "scalars_math.h"
#include "shared_test.h"
#include "test_context.h"
#include <gtest/gtest.h>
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
};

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

TEST_F(ComputeUltilityTest, TestParallelSumDouble) {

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
        257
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


