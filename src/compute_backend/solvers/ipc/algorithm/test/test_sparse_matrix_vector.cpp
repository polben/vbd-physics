#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "shared_test.h"
#include "sparse_matrix_vector.h"
#include "test_context.h"
#include <gtest/gtest.h>
#include <memory>
#include <vector>


class TestSparseMatrixVector : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;
    std::unique_ptr<ComputeBufferManager> bufferManager;
    std::unique_ptr<ComputeDispatcher> computeDispatcher;

    std::unique_ptr<SparseMatrixVector> sparseMatrixVectorOperator;
    
protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());

        bufferManager = std::make_unique<ComputeBufferManager>(ctx.get());
        computeDispatcher = std::make_unique<ComputeDispatcher>(ctx.get(), bufferManager.get());

        sparseMatrixVectorOperator = std::make_unique<SparseMatrixVector>(computeDispatcher.get());
    }

    void TearDown() override{
        

    }

};



/*
TEST_F(TestSparseMatrixVector, MultiplySmall){


    std::vector<dvec3> v(1);
    std::vector<idmat3> m(1);

    v[0] = dvec3(1,2,3);
    m[0].m = dmat3::identity * 2;
    m[0].r = 0;
    m[0].c = 0;


    std::string M = "testMatrix";
    std::string V = "testVector";

    ComputeUtilities::ensureBuffer<dvec3>(V, 1, bufferManager.get());
    ComputeUtilities::ensureBuffer<idmat3>(M, 1, bufferManager.get());
    
    bufferManager->setData(V, v);
    bufferManager->setData(M, m);


    sparseMatrixVectorOperator->Multiply(M, V);

    std::vector<dvec3> result;
    bufferManager->getData(sparseMatrixVectorOperator->GetHVP(), result);

    SharedMath::ASSERT_DVEC3(result[0], v[0] * 2);
}


TEST_F(TestSparseMatrixVector, Multiply1x2){


    idmat3 m00, m01;
    dvec3 v0, v1;

    m00.r = 0;
    m00.c = 0;
    m00.m = dmat3::identity;

    m01.r = 0;
    m01.c = 1;
    m01.m = dmat3::identity;

    v0 = dvec3(1);
    v1 = dvec3(1);

    std::vector<dvec3> v = {v0, v1};
    std::vector<idmat3> m = {m00, m01};

    std::string V = "testVector";
    std::string M = "testMatrix";

    ComputeUtilities::ensureBuffer<dvec3>(V, 2, bufferManager.get());
    ComputeUtilities::ensureBuffer<idmat3>(M, 2, bufferManager.get());
    
    bufferManager->setData(V, v);
    bufferManager->setData(M, m);


    sparseMatrixVectorOperator->Multiply(M, V);

    std::vector<dvec3> output;
    bufferManager->getData(sparseMatrixVectorOperator->GetHVP(), output);

    SharedMath::ASSERT_DVEC3(output[1], dvec3(0));

    SharedMath::ASSERT_DVEC3(output[0], 2 * dvec3(1));



}


TEST_F(TestSparseMatrixVector, MultiplyLargeIdentity){

    int matrixSize = 10;
    std::vector<dvec3> v(matrixSize);
    std::vector<idmat3> m(matrixSize * matrixSize);

    for(int row = 0; row < matrixSize; row++){
        for(int col = 0; col < matrixSize; col++){
            idmat3 imatrix;
            imatrix.r = row;
            imatrix.c = col;

            if(row == col){
                imatrix.m = dmat3::identity;
                m[row * matrixSize + col] = imatrix;
            }else{
                imatrix.m = dmat3::zero;
                m[row * matrixSize + col] = imatrix;
            }
        }
    }

    for(int i = 0; i < matrixSize; i++){
        v[i] = dvec3(i);
    }



    std::string M = "testMatrix";
    std::string V = "testVector";

    ComputeUtilities::ensureBuffer<dvec3>(V, matrixSize, bufferManager.get());
    ComputeUtilities::ensureBuffer<idmat3>(M, matrixSize * matrixSize, bufferManager.get());
    
    bufferManager->setData(V, v);
    bufferManager->setData(M, m);


    sparseMatrixVectorOperator->Multiply(M, V);

    std::vector<dvec3> result;
    bufferManager->getData(sparseMatrixVectorOperator->GetHVP(), result);

    for(int i = 0; i < matrixSize; i++){
        SharedMath::ASSERT_DVEC3(result[i], dvec3(i));
    }
}


TEST_F(TestSparseMatrixVector, MultiplyLarge){

    int matrixSize = 10;
    std::vector<dvec3> v(matrixSize);
    std::vector<idmat3> m(matrixSize * matrixSize);

    for(int row = 0; row < matrixSize; row++){
        for(int col = 0; col < matrixSize; col++){
            idmat3 imatrix;
            imatrix.r = row;
            imatrix.c = col;

            imatrix.m = dmat3::identity * row * col;
            m[row * matrixSize + col] = imatrix;
        }
    }

    for(int i = 0; i < matrixSize; i++){
        v[i] = dvec3(i);
    }



    std::string M = "testMatrix";
    std::string V = "testVector";

    ComputeUtilities::ensureBuffer<dvec3>(V, matrixSize, bufferManager.get());
    ComputeUtilities::ensureBuffer<idmat3>(M, matrixSize * matrixSize, bufferManager.get());
    
    bufferManager->setData(V, v);
    bufferManager->setData(M, m);


    sparseMatrixVectorOperator->Multiply(M, V);

    std::vector<dvec3> result;
    bufferManager->getData(sparseMatrixVectorOperator->GetHVP(), result);

    for(int row = 0; row < matrixSize; row++){
        dvec3 sum = dvec3(0);

        for(int col = 0; col < matrixSize; col++){
            dmat3 mProd = dmat3::identity * row * col;
            dvec3 vIn = v[col];
            sum += mProd * vIn;
        }

        SharedMath::ASSERT_DVEC3(sum, result[row]);
    }
}

*/