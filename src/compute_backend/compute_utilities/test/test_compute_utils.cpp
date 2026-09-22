#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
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

