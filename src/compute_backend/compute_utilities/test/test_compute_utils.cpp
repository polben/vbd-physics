#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "double_math.h"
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

/*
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

*/
