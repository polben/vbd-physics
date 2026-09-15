#include <gtest/gtest.h>
#include <memory>
#include <vector>

#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "test_context.h"

TEST(DoubleMathTest, Dvec3Strides)
{
    std::unique_ptr<Application> app = std::make_unique<Application>();
    app->init();

    std::unique_ptr<TestContext> testContext = std::make_unique<TestContext>(app.get());
    std::unique_ptr<ComputeBufferManager> bm = std::make_unique<ComputeBufferManager>(testContext.get());
    std::unique_ptr<ComputeDispatcher> dispatcher = std::make_unique<ComputeDispatcher>(testContext.get(), bm.get());

    std::vector<dvec3> dvecs;
    
    const int kNumElements = 100;
    for(int i = 0; i < kNumElements; i++){
        dvecs.push_back(dvec3(1));
    }

    for(int i = 0; i < kNumElements; i++){
        dvec3 v = dvecs[i];
        
        ASSERT_DOUBLE_EQ(v.x, double(1));
        ASSERT_DOUBLE_EQ(v.y, double(1));
        ASSERT_DOUBLE_EQ(v.z, double(1));
    }

    const std::string DVEC3_BUFFER_IN = "dvecTestBuffer1";
    const std::string DVEC3_BUFFER_OUT = "dvecTestBuffer2";
    ComputeUtilities::ensureBuffer<dvec3>(DVEC3_BUFFER_IN, kNumElements, bm.get());
    ComputeUtilities::ensureBuffer<dvec3>(DVEC3_BUFFER_OUT, kNumElements, bm.get());
    bm->setData(DVEC3_BUFFER_IN, dvecs);

    DispatchConfig prefixConfig(kNumElements);
    prefixConfig.Buffer(DVEC3_BUFFER_IN);
    prefixConfig.Buffer(DVEC3_BUFFER_OUT);
    prefixConfig.Uniform("numElements", (unsigned int)kNumElements);
    dispatcher->Dispatch("test_dvec3_align.comp", prefixConfig);

    std::vector<dvec3> out;
    bm->getData(DVEC3_BUFFER_OUT, out);

    for(int i = 0; i < kNumElements; i++){
        dvec3 v = out[i];
        
        ASSERT_DOUBLE_EQ(v.x, double(i));
        ASSERT_DOUBLE_EQ(v.y, double(i));
        ASSERT_DOUBLE_EQ(v.z, double(i));

        ASSERT_DOUBLE_EQ(v._padding, double(0));


    }

}

TEST(DoubleMathTest, Dmat3Strides)
{
    std::unique_ptr<Application> app = std::make_unique<Application>();
    app->init();

    std::unique_ptr<TestContext> testContext = std::make_unique<TestContext>(app.get());
    std::unique_ptr<ComputeBufferManager> bm = std::make_unique<ComputeBufferManager>(testContext.get());
    std::unique_ptr<ComputeDispatcher> dispatcher = std::make_unique<ComputeDispatcher>(testContext.get(), bm.get());

    std::vector<dmat3> inMats;
    
    const int kNumElements = 100;
    for(int i = 0; i < kNumElements; i++){
        inMats.push_back(dmat3::identity);
    }

    for(int i = 0; i < kNumElements; i++){
        dmat3 m = inMats[i];
        
        ASSERT_DOUBLE_EQ(m.c0.x, double(1));
        ASSERT_DOUBLE_EQ(m.c0.y, double(0));
        ASSERT_DOUBLE_EQ(m.c0.z, double(0));

        ASSERT_DOUBLE_EQ(m.c1.x, double(0));
        ASSERT_DOUBLE_EQ(m.c1.y, double(1));
        ASSERT_DOUBLE_EQ(m.c1.z, double(0));

        ASSERT_DOUBLE_EQ(m.c2.x, double(0));
        ASSERT_DOUBLE_EQ(m.c2.y, double(0));
        ASSERT_DOUBLE_EQ(m.c2.z, double(1));

    }

    const std::string DMAT3_IN = "dmat3Test1";
    const std::string DMAT3_OUT = "dmat3Test1";

    ComputeUtilities::ensureBuffer<dmat3>(DMAT3_IN, kNumElements, bm.get());
    ComputeUtilities::ensureBuffer<dmat3>(DMAT3_OUT, kNumElements, bm.get());
    bm->setData(DMAT3_IN, inMats);

    DispatchConfig matrixTestConfig(kNumElements);
    matrixTestConfig.Buffer(DMAT3_IN);
    matrixTestConfig.Buffer(DMAT3_OUT);
    matrixTestConfig.Uniform("numElements", (unsigned int)kNumElements);
    dispatcher->Dispatch("test_dmat3_align.comp", matrixTestConfig);

    std::vector<dmat3> out;
    bm->getData(DMAT3_OUT, out);

    for(int i = 0; i < kNumElements; i++){
        dmat3 m = out[i];

        if(i % 2 == 0){
            ASSERT_DOUBLE_EQ(m.c0.x, i);
            ASSERT_DOUBLE_EQ(m.c0.y, i * 2);
            ASSERT_DOUBLE_EQ(m.c0.z, i * 3);

        }else{
            ASSERT_DOUBLE_EQ(m.c2.y, -1);
        }
    }

}

TEST(DoubleMathTest, Dmat3Dvec3Multiply)
{
    std::unique_ptr<Application> app = std::make_unique<Application>();
    app->init();

    std::unique_ptr<TestContext> testContext = std::make_unique<TestContext>(app.get());
    std::unique_ptr<ComputeBufferManager> bm = std::make_unique<ComputeBufferManager>(testContext.get());
    std::unique_ptr<ComputeDispatcher> dispatcher = std::make_unique<ComputeDispatcher>(testContext.get(), bm.get());

    std::vector<dmat3> inMats;
    std::vector<dvec3> inVecs;
    
    const int kNumElements = 100;
    for(int i = 0; i < kNumElements; i++){
        if(i % 2 == 0){
            inMats.push_back(dmat3::identity);
        }else{
            inMats.push_back(dmat3(
                dvec3(i),
                dvec3(i*2),
                dvec3(i*3)
            ));
        }
        inVecs.push_back(dvec3(i));
    }

    const std::string DMAT3_IN = "dmat3in1";
    const std::string DVEC3_IN = "dvec3in1";
    const std::string DVEC3_OUT = "dvec3out1";

    ComputeUtilities::ensureBuffer<dmat3>(DMAT3_IN, kNumElements, bm.get());
    ComputeUtilities::ensureBuffer<dvec3>(DVEC3_IN, kNumElements, bm.get());
    ComputeUtilities::ensureBuffer<dvec3>(DVEC3_OUT, kNumElements, bm.get());
    bm->setData(DMAT3_IN, inMats);
    bm->setData(DVEC3_IN, inVecs);

    DispatchConfig matrixMultiplyTest(kNumElements);
    matrixMultiplyTest.Buffer(DMAT3_IN);
    matrixMultiplyTest.Buffer(DVEC3_IN);
    matrixMultiplyTest.Buffer(DVEC3_OUT);
    matrixMultiplyTest.Uniform("numElements", (unsigned int)kNumElements);
    dispatcher->Dispatch("test_dmat3_multiply.comp", matrixMultiplyTest);

    std::vector<dvec3> out;
    bm->getData(DVEC3_OUT, out);

    for(int i = 0; i < kNumElements; i++){
        dmat3 m = inMats[i];
        dvec3 v = inVecs[i];
        dvec3 expected = out[i];
        dvec3 actual = m * v;

        ASSERT_DOUBLE_EQ(expected.x, actual.x);
        ASSERT_DOUBLE_EQ(expected.y, actual.y);
        ASSERT_DOUBLE_EQ(expected.z, actual.z);

    }

}