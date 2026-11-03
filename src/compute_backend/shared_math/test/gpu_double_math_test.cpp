#include <gtest/gtest.h>
#include <memory>
#include <vector>

#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "shared_test.h"
#include "test_context.h"


class DoubleMathTest : public ::testing::Test{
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


TEST_F(DoubleMathTest, Dvec3Strides)
{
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
    ComputeUtilities::ensureBuffer<dvec3>(DVEC3_BUFFER_IN, kNumElements, bufferManager.get());
    ComputeUtilities::ensureBuffer<dvec3>(DVEC3_BUFFER_OUT, kNumElements, bufferManager.get());
    bufferManager->setData(DVEC3_BUFFER_IN, dvecs);

    DispatchConfig prefixConfig(kNumElements);
    prefixConfig.Buffer(DVEC3_BUFFER_IN);
    prefixConfig.Buffer(DVEC3_BUFFER_OUT);
    prefixConfig.Uniform("numElements", (unsigned int)kNumElements);
    computeDispatcher->Dispatch("test_dvec3_align.comp", prefixConfig);

    std::vector<dvec3> out;
    bufferManager->getData(DVEC3_BUFFER_OUT, out);

    for(int i = 0; i < kNumElements; i++){
        dvec3 v = out[i];
        
        ASSERT_DOUBLE_EQ(v.x, double(i));
        ASSERT_DOUBLE_EQ(v.y, double(i));
        ASSERT_DOUBLE_EQ(v.z, double(i));

        ASSERT_DOUBLE_EQ(v._padding, double(0));


    }

}

TEST_F(DoubleMathTest, Dmat3Strides)
{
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
    const std::string DMAT3_OUT = "dmat3Test2";

    ComputeUtilities::ensureBuffer<dmat3>(DMAT3_IN, kNumElements, bufferManager.get());
    ComputeUtilities::ensureBuffer<dmat3>(DMAT3_OUT, kNumElements, bufferManager.get());
    bufferManager->setData(DMAT3_IN, inMats);

    DispatchConfig matrixTestConfig(kNumElements);
    matrixTestConfig.Buffer(DMAT3_IN);
    matrixTestConfig.Buffer(DMAT3_OUT);
    matrixTestConfig.Uniform("numElements", (unsigned int)kNumElements);
    computeDispatcher->Dispatch("test_dmat3_align.comp", matrixTestConfig);

    std::vector<dmat3> out;
    bufferManager->getData(DMAT3_OUT, out);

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

TEST_F(DoubleMathTest, Dmat3Dvec3Multiply)
{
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

    ComputeUtilities::ensureBuffer<dmat3>(DMAT3_IN, kNumElements, bufferManager.get());
    ComputeUtilities::ensureBuffer<dvec3>(DVEC3_IN, kNumElements, bufferManager.get());
    ComputeUtilities::ensureBuffer<dvec3>(DVEC3_OUT, kNumElements, bufferManager.get());
    bufferManager->setData(DMAT3_IN, inMats);
    bufferManager->setData(DVEC3_IN, inVecs);

    DispatchConfig matrixMultiplyTest(kNumElements);
    matrixMultiplyTest.Buffer(DMAT3_IN);
    matrixMultiplyTest.Buffer(DVEC3_IN);
    matrixMultiplyTest.Buffer(DVEC3_OUT);
    matrixMultiplyTest.Uniform("numElements", (unsigned int)kNumElements);
    computeDispatcher->Dispatch("test_dmat3_multiply.comp", matrixMultiplyTest);

    std::vector<dvec3> out;
    bufferManager->getData(DVEC3_OUT, out);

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


TEST_F(DoubleMathTest, TestIDmat3Align){

    int numElements = 100;
    std::vector<idmat3> m(numElements);
    std::vector<dvec3> v(numElements);
    for(int i = 0; i < numElements; i++){
        m[i].m = dmat3::identity * i;
        m[i].r = i;
        m[i].c = i * 2;
        m[i].elementId = i * 3;
        v[i] = dvec3(i);
    }

    std::string M = "testMatrixBuffer";
    std::string V = "testVectorBuffer";
    std::string ROW_TEST = "rowTestBuffer";
    std::string COL_TEST = "colTestBuffer";

    ComputeUtilities::ensureBuffer<idmat3>(M, numElements, bufferManager.get());
    ComputeUtilities::ensureBuffer<dvec3>(V, numElements, bufferManager.get());
    ComputeUtilities::ensureBuffer<unsigned int>(ROW_TEST, numElements, bufferManager.get());
    ComputeUtilities::ensureBuffer<unsigned int>(COL_TEST, numElements, bufferManager.get());
    bufferManager->setData(M, m);
    bufferManager->setData(V, v);

    ComputeUtilities::ZeroUint(computeDispatcher.get(), COL_TEST);
    ComputeUtilities::ZeroUint(computeDispatcher.get(), ROW_TEST);

    std::vector<idmat3> testInputMatrices;
    bufferManager->getData(M, testInputMatrices);
    std::vector<dvec3> testInputVectors;
    bufferManager->getData(V, testInputVectors);
    std::vector<unsigned int> testInputRows;
    bufferManager->getData(ROW_TEST, testInputRows);
    std::vector<unsigned int> testInputColumns;
    bufferManager->getData(COL_TEST, testInputColumns);
    

    for(int i = 0; i < numElements; i++){
        idmat3 mi = testInputMatrices[i];
        dvec3 vi = testInputVectors[i];
        unsigned int ci = testInputColumns[i];
        unsigned int ri = testInputRows[i];

        ASSERT_EQ(ci, 0);
        ASSERT_EQ(ri, 0);

        SharedMath::ASSERT_DMAT3(mi.m, dmat3::identity * i);
        SharedMath::ASSERT_DVEC3(vi, dvec3(i));

    }


    DispatchConfig testDmat3AlignConfig(numElements);
    testDmat3AlignConfig.Buffer(M);
    testDmat3AlignConfig.Buffer(V);
    testDmat3AlignConfig.Buffer(ROW_TEST);
    testDmat3AlignConfig.Buffer(COL_TEST);
    testDmat3AlignConfig.Uniform("numElements", (unsigned int)numElements);
    computeDispatcher->Dispatch("test_idmat3_align.comp", testDmat3AlignConfig);

    std::vector<dvec3> outputVec;
    bufferManager->getData(V, outputVec);
    std::vector<unsigned int> outputRow;
    bufferManager->getData(ROW_TEST, outputRow);
    std::vector<unsigned int> outputCol;
    bufferManager->getData(COL_TEST, outputCol);

    std::vector<idmat3> testOutputMatrices;
    bufferManager->getData(M, testOutputMatrices);
    
    for(int i = 0; i < numElements; i++){
        ASSERT_EQ(outputRow[i], i);
        ASSERT_EQ(outputCol[i], i * 2);
        ASSERT_EQ(testOutputMatrices[i].elementId, i * 3 + 7);

        dmat3 mIn = m[i].m;
        dvec3 vIn = v[i];

        dvec3 expected = mIn * vIn;
        SharedMath::ASSERT_DVEC3(outputVec[i], expected);
    }

}

TEST_F(DoubleMathTest, TestTetrahedronAlign){
    int numTets = 100;

    std::vector<tetrahedron> originalInputTetras(numTets);

    for(int i = 0; i < numTets; i++){
        tetrahedron t;
        t.v0 = i;
        t.v1 = i;
        t.v2 = i;
        t.v3 = i;
        t.restVolume = (double)i;

        originalInputTetras[i] = t;
    }

    std::string INPUT_TETS = "testTetrahedronAlignInput";
    std::string OUTPUT_TETS = "testTetrahedronAlignOutput";

    ComputeUtilities::ensureBuffer<tetrahedron>(INPUT_TETS, numTets, bufferManager.get());
    ComputeUtilities::ensureBuffer<tetrahedron>(OUTPUT_TETS, numTets, bufferManager.get());

    bufferManager->setData(INPUT_TETS, originalInputTetras);

    DispatchConfig testTetraAlignComp(numTets);
    testTetraAlignComp.Buffer(INPUT_TETS);
    testTetraAlignComp.Buffer(OUTPUT_TETS);
    testTetraAlignComp.Uniform("numTets", (unsigned int)numTets);
    computeDispatcher->Dispatch("test_tetrahedron_align.comp", testTetraAlignComp);

    std::vector<tetrahedron> outputTets;
    std::vector<tetrahedron> modifiedInputTets;

    bufferManager->getData(INPUT_TETS, modifiedInputTets);
    bufferManager->getData(OUTPUT_TETS, outputTets);

    for(int i = 0; i < numTets; i++){
        tetrahedron originalInput = originalInputTetras[i];

        // test modified input
        tetrahedron modifiedInput = modifiedInputTets[i];
        ASSERT_EQ(modifiedInput.v0, originalInput.v0 * 2) << "Invalid modified input";
        ASSERT_EQ(modifiedInput.v1, originalInput.v1 * 3) << "Invalid modified input";
        ASSERT_EQ(modifiedInput.v2, originalInput.v2 * 4) << "Invalid modified input";
        ASSERT_EQ(modifiedInput.v3, originalInput.v3 * 5) << "Invalid modified input";
        ASSERT_EQ(modifiedInput.restVolume, originalInput.restVolume * 6) << "Invalid modified input";


        // test output
        tetrahedron output = outputTets[i];
        tetrahedron expected = originalInput;
        expected.v0 += 1;
        expected.restVolume += 1.0;

        ASSERT_EQ(expected.v0, output.v0) << "Invalid output";
        ASSERT_EQ(expected.restVolume, output.restVolume) << "Invalid output";

    }
}

TEST_F(DoubleMathTest, TestDmat3x4x4Align){
    int numMats = 100;

    std::vector<dmat3x4x4> originalInputMats(numMats);

    for(int i = 0; i < numMats; i++){
        dmat3x4x4 m;
        m.m00 = dmat3::identity * 1 * i;
        m.m01 = dmat3::identity * 2 * i;
        m.m02 = dmat3::identity * 3 * i;
        m.m03 = dmat3::identity * 4 * i;
        
        m.m10 = dmat3::identity * 5 * i;
        m.m11 = dmat3::identity * 6 * i;
        m.m12 = dmat3::identity * 7 * i;
        m.m13 = dmat3::identity * 8 * i;

        m.m20 = dmat3::identity * 9 * i;
        m.m21 = dmat3::identity * 10 * i;
        m.m22 = dmat3::identity * 11 * i;
        m.m23 = dmat3::identity * 12 * i;

        m.m30 = dmat3::identity * 13 * i;
        m.m31 = dmat3::identity * 14 * i;
        m.m32 = dmat3::identity * 15 * i;
        m.m33 = dmat3::identity * 16 * i;

        originalInputMats[i] = m;

    }

    std::string INPUT_MATS = "testDmat3x4x4AlignInput";
    std::string OUTPUT_MATS = "testDmat3x4x4AlignOutput";

    ComputeUtilities::ensureBuffer<dmat3x4x4>(INPUT_MATS, numMats, bufferManager.get());
    ComputeUtilities::ensureBuffer<dmat3x4x4>(OUTPUT_MATS, numMats, bufferManager.get());

    bufferManager->setData(INPUT_MATS, originalInputMats);

    DispatchConfig testDmat3x4x4AlignComp(numMats);
    testDmat3x4x4AlignComp.Buffer(INPUT_MATS);
    testDmat3x4x4AlignComp.Buffer(OUTPUT_MATS);
    testDmat3x4x4AlignComp.Uniform("numMats", (unsigned int)numMats);
    computeDispatcher->Dispatch("test_dmat3x4x4_align.comp", testDmat3x4x4AlignComp);

    std::vector<dmat3x4x4> outputMats;
    std::vector<dmat3x4x4> modifiedInputMats;

    bufferManager->getData(INPUT_MATS, modifiedInputMats);
    bufferManager->getData(OUTPUT_MATS, outputMats);

    for(int i = 0; i < numMats; i++){
        dmat3x4x4 originalInput = originalInputMats[i];

        // test modified input
        dmat3x4x4 modifiedInput = modifiedInputMats[i];
        SharedMath::ASSERT_DMAT3(modifiedInput.m00, originalInput.m00 * 2);
        SharedMath::ASSERT_DMAT3(modifiedInput.m10, originalInput.m10 * 3);
        SharedMath::ASSERT_DMAT3(modifiedInput.m22, originalInput.m22 * 4);
        SharedMath::ASSERT_DMAT3(modifiedInput.m32, originalInput.m32 * 5);
        SharedMath::ASSERT_DMAT3(modifiedInput.m33, originalInput.m33 * 6);


        // test output
        dmat3x4x4 output = outputMats[i];
        SharedMath::ASSERT_DMAT3(output.m00, originalInput.m00 * 2);
        SharedMath::ASSERT_DMAT3(output.m10, originalInput.m10 * 2);
        SharedMath::ASSERT_DMAT3(output.m22, originalInput.m22 * 2);
        SharedMath::ASSERT_DMAT3(output.m32, originalInput.m32 * 2);
        SharedMath::ASSERT_DMAT3(output.m33, originalInput.m33 * 2);

        SharedMath::ASSERT_DMAT3(output.m01, originalInput.m01);
        SharedMath::ASSERT_DMAT3(output.m02, originalInput.m02);
        SharedMath::ASSERT_DMAT3(output.m03, originalInput.m03);

        SharedMath::ASSERT_DMAT3(output.m30, originalInput.m30);
        SharedMath::ASSERT_DMAT3(output.m31, originalInput.m31);



    }
}

TEST_F(DoubleMathTest, TestGrabConstraintAlign)
{
    const unsigned int numConstraints = 100;

    std::vector<grabconstraint> original(numConstraints);

    for (unsigned int i = 0; i < numConstraints; i++) {
        original[i].targetPos = dvec3(
            double(i) + 0.25,
            double(i) + 0.5,
            double(i) + 0.75
        );

        original[i].targetIndex = i;
    }

    const std::string INPUT = "testGrabConstraintAlignInput";
    const std::string OUTPUT = "testGrabConstraintAlignOutput";

    ComputeUtilities::ensureBuffer<grabconstraint>(
        INPUT, numConstraints, bufferManager.get()
    );

    ComputeUtilities::ensureBuffer<grabconstraint>(
        OUTPUT, numConstraints, bufferManager.get()
    );

    bufferManager->setData(INPUT, original);

    DispatchConfig config(numConstraints);
    config.Buffer(INPUT);
    config.Buffer(OUTPUT);
    config.Uniform("numConstraints", numConstraints);

    computeDispatcher->Dispatch(
        "test_grabconstraint_align.comp", config
    );

    std::vector<grabconstraint> modifiedInput;
    std::vector<grabconstraint> output;

    bufferManager->getData(INPUT, modifiedInput);
    bufferManager->getData(OUTPUT, output);

    ASSERT_EQ(modifiedInput.size(), numConstraints);
    ASSERT_EQ(output.size(), numConstraints);

    for (unsigned int i = 0; i < numConstraints; i++) {
        const grabconstraint& src = original[i];
        const grabconstraint& modified = modifiedInput[i];
        const grabconstraint& result = output[i];

        // Check modified input.
        ASSERT_DOUBLE_EQ(
            modified.targetPos.x, src.targetPos.x * 2.0
        ) << "Input targetPos.x mismatch at " << i;

        ASSERT_DOUBLE_EQ(
            modified.targetPos.y, src.targetPos.y * 3.0
        ) << "Input targetPos.y mismatch at " << i;

        ASSERT_DOUBLE_EQ(
            modified.targetPos.z, src.targetPos.z * 4.0
        ) << "Input targetPos.z mismatch at " << i;

        ASSERT_EQ(
            modified.targetIndex, src.targetIndex * 5u
        ) << "Input targetIndex mismatch at " << i;
        

        // Check output retains original values.
        ASSERT_DOUBLE_EQ(
            result.targetPos.x, src.targetPos.x
        ) << "Output targetPos.x mismatch at " << i;

        ASSERT_DOUBLE_EQ(
            result.targetPos.y, src.targetPos.y
        ) << "Output targetPos.y mismatch at " << i;

        ASSERT_DOUBLE_EQ(
            result.targetPos.z, src.targetPos.z
        ) << "Output targetPos.z mismatch at " << i;

        ASSERT_DOUBLE_EQ(
            result.targetPos._padding, 0.0
        ) << "Output padding mismatch at " << i;

        ASSERT_EQ(
            result.targetIndex, src.targetIndex
        ) << "Output targetIndex mismatch at " << i;
    }

}