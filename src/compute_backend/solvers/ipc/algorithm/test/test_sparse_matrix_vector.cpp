#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "logging.h"
#include "shared_test.h"
#include "sparse_matrix_vector.h"
#include "test_context.h"
#include <chrono>
#include <gtest/gtest.h>
#include <memory>
#include <vector>


class TestSparseMatrixVector : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;


    std::unique_ptr<SparseMatrixVector> sparseMatrixVectorOperator;
    std::unique_ptr<IpcSolver> solver;
    
protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        sparseMatrixVectorOperator = std::make_unique<SparseMatrixVector>(solver.get());
    }

    void TearDown() override{
        

    }

};

/*
TEST_F(TestSparseMatrixVector, TestFasterInBulk){
    
    const auto& bm = solver->BufferManager();

    int numElementsVector = 1000000;
    
    std::vector<dvec3> inputVector;
    std::vector<idmat3> inputMatrix;
    for(int i = 0; i < numElementsVector; i++){
        
        inputVector.push_back(dvec3(i));


        if (i > 5 && i < numElementsVector - 5)
        {
            idmat3 Hdiag_p1;
            Hdiag_p1.r = i;
            Hdiag_p1.c = i - 1;
            Hdiag_p1.m = dmat3::identity;

            idmat3 Hdiag_m1;
            Hdiag_m1.r = i;
            Hdiag_m1.c = i + 1;
            Hdiag_m1.m = dmat3::identity;

            idmat3 Hdiag_p2;
            Hdiag_p2.r = i;
            Hdiag_p2.c = i - 2;
            Hdiag_p2.m = dmat3::identity;

            idmat3 Hdiag_m2;
            Hdiag_m2.r = i;
            Hdiag_m2.c = i + 2;
            Hdiag_m2.m = dmat3::identity;

            idmat3 Hdiag_p3;
            Hdiag_p3.r = i;
            Hdiag_p3.c = i - 3;
            Hdiag_p3.m = dmat3::identity;

            idmat3 Hdiag_m3;
            Hdiag_m3.r = i;
            Hdiag_m3.c = i + 3;
            Hdiag_m3.m = dmat3::identity;

            inputMatrix.push_back(Hdiag_p1);
            inputMatrix.push_back(Hdiag_m1);
            inputMatrix.push_back(Hdiag_p2);
            inputMatrix.push_back(Hdiag_m2);
            inputMatrix.push_back(Hdiag_p3);
            inputMatrix.push_back(Hdiag_m3);
        }

        idmat3 Hdiag;
        Hdiag.r = i;
        Hdiag.c = i;
        Hdiag.m = dmat3::identity;

        inputMatrix.push_back(Hdiag);


    }

    const std::string kIN_VEC = "speedtestVector";
    const std::string kIN_MAT = "speedtestMatrix";

    ComputeUtilities::ensureBuffer<dvec3>(kIN_VEC, inputVector.size(), bm);
    ComputeUtilities::ensureBuffer<idmat3>(kIN_MAT, inputMatrix.size(), bm);

    solver->BufferManager()->setData(kIN_VEC, inputVector);
    solver->BufferManager()->setData(kIN_MAT, inputMatrix);

    double elapsedBaseline;
    double elapsedFlat;

    sparseMatrixVectorOperator->SortMatrix(kIN_MAT, true);


    sparseMatrixVectorOperator->Multiply(kIN_VEC, &elapsedBaseline);


    sparseMatrixVectorOperator->FlattenMatrix(kIN_MAT);


    sparseMatrixVectorOperator->MultiplyTiled(kIN_VEC, &elapsedFlat);
    

    bool printResultsAndFail = true;


    LOG_INFO() << "[TestSparseMatrixVector, TestFasterInBulk] baseline: " << elapsedBaseline << "ms";
    LOG_INFO() << "[TestSparseMatrixVector, TestFasterInBulk] flat: " << elapsedFlat << "ms";

    //ASSERT_LT(flatDuration, standardDuration) << "Flat hvp is slower than the standard";

    

    std::vector<dvec3> resultStandard;
    bm->getData(sparseMatrixVectorOperator->GetHVP(), resultStandard);
    std::vector<dvec3> resultTiled;
    bm->getData(sparseMatrixVectorOperator->GetHVP(), resultTiled);

    ASSERT_EQ(resultTiled.size(), resultStandard.size());

    for(int i = 0; i < resultStandard.size(); i++){
        SharedMath::ASSERT_DVEC3(resultTiled[i], resultStandard[i]);
    }

    if(printResultsAndFail){
        ASSERT_TRUE(false);
    }
    
}

TEST_F(TestSparseMatrixVector, MatchFlatWithBulk)
{
    // Input vector.
    std::vector<dvec3> v = {
        dvec3(1.0, 2.0, 3.0),
        dvec3(4.0, 5.0, 6.0),
        dvec3(7.0, 8.0, 9.0),
        dvec3(10.0, 11.0, 12.0)
    };

    // Construct a sparse block matrix with unique (row, col) pairs.
    std::vector<idmat3> matrix;

    auto addEntry = [&](unsigned int row, unsigned int col, double scale)
    {
        idmat3 entry;
        entry.r = row;
        entry.c = col;
        entry.m = dmat3::identity * scale;
        matrix.push_back(entry);
    };


    addEntry(0, 0, 2.0);
    addEntry(1, 1, 4.0);
    // note: skip row 2, so we expect that hvp to be 0.0
    //addEntry(2, 0, 6.0);
    //addEntry(2, 3, 7.0);
    addEntry(3, 1, 8.0);
    
    // note: the implementation zeros out hvp, and that operation is merged
    // with the initial scatter. that will not work is there are less matrix entries then input vector elements
    // more precisely, if a row is empty
    bool printWarning = true;
    if(!printWarning){
        addEntry(3, 1, 8.0);
        addEntry(3, 1, 8.0);
        addEntry(3, 1, 8.0);
        addEntry(3, 1, 8.0);
    }

    std::string VEC = "hvpTestD3Vector";
    ComputeUtilities::ensureBuffer<dvec3>(VEC, v.size(), solver->BufferManager());
    solver->BufferManager()->setData(VEC, v);

    std::string MAT = "hvpTestMatrixMatchTest";
    ComputeUtilities::ensureBuffer<idmat3>(MAT, matrix.size(), solver->BufferManager());
    solver->BufferManager()->setData(MAT, matrix);
    
    // note: set some stale data
    ComputeUtilities::ensureBuffer<dvec3>(sparseMatrixVectorOperator->GetHVP(), v.size(), solver->BufferManager());
    std::vector<dvec3> staleOutput(v.size(), dvec3(99999));
    solver->bufferManager->setData(sparseMatrixVectorOperator->GetHVP(), staleOutput);

    
    sparseMatrixVectorOperator->SortMatrix(MAT, true);
    
        sparseMatrixVectorOperator->Multiply(VEC);

    
    std::vector<dvec3> referenceResult;
    solver->BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), referenceResult);

    solver->bufferManager->setData(sparseMatrixVectorOperator->GetHVP(), staleOutput);


        sparseMatrixVectorOperator->MultiplyTiled(VEC);

    std::vector<dvec3> tiledOutput;
    solver->bufferManager->getData(sparseMatrixVectorOperator->GetHVP(), tiledOutput);


    ASSERT_EQ(tiledOutput.size(), referenceResult.size());

    for(int i = 0; i < referenceResult.size(); i++){
        SharedMath::ASSERT_DVEC3(tiledOutput[i], referenceResult[i]);
    }

    ASSERT_FALSE(printWarning);
}
*/


TEST_F(TestSparseMatrixVector, MultiplyLargeDense)
{
    const int numVec = 128;

    std::vector<dvec3> v(numVec);
    std::vector<idmat3> matrix;

    for (int i = 0; i < numVec; ++i)
    {
        v[i] = dvec3(i + 1, i + 2, i + 3);
    }

    // Build a dense matrix with deterministic block values.
    for (int row = 0; row < numVec; ++row)
    {
        for (int col = 0; col < numVec; ++col)
        {
            idmat3 entry;
            entry.r = row;
            entry.c = col;

            double scale = ((row + col) % 7 + 1) * 0.1;
            entry.m = dmat3::identity * scale;

            matrix.push_back(entry);
        }
    }

    const std::string M = "denseMatrix";
    const std::string V = "denseVector";

    ComputeUtilities::ensureBuffer<dvec3>(
        V, numVec, solver->BufferManager());

    ComputeUtilities::ensureBuffer<idmat3>(
        M, static_cast<int>(matrix.size()), solver->BufferManager());

    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, matrix);

    sparseMatrixVectorOperator->SortMatrix(M);
    sparseMatrixVectorOperator->Multiply(V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(
        sparseMatrixVectorOperator->GetHVP(), result);

    ASSERT_EQ(result.size(), numVec);

    std::vector<dvec3> expected(numVec, dvec3(0.0));

    for (auto& entry : matrix)
    {
        expected[entry.r] += entry.m * v[entry.c];
    }

    for (int row = 0; row < numVec; ++row)
    {
        SharedMath::ASSERT_DVEC3(result[row], expected[row]);
    }
}


TEST_F(TestSparseMatrixVector, MultiplyBoundaryEntries)
{
    const int numVec = 6;

    std::vector<dvec3> v = {
        dvec3(1, 2, 3),
        dvec3(2, 3, 4),
        dvec3(3, 4, 5),
        dvec3(4, 5, 6),
        dvec3(5, 6, 7),
        dvec3(6, 7, 8)
    };

    std::vector<idmat3> matrix;

    auto addEntry = [&](unsigned int row, unsigned int col, double scale)
    {
        idmat3 entry;
        entry.r = row;
        entry.c = col;
        entry.m = dmat3::identity * scale;
        matrix.push_back(entry);
    };

    addEntry(0, 0, 2.0);
    addEntry(0, 5, 3.0);
    addEntry(2, 0, 4.0);
    addEntry(2, 5, 5.0);
    addEntry(5, 0, 6.0);
    addEntry(5, 5, 7.0);

    const std::string M = "boundaryMatrix";
    const std::string V = "boundaryVector";

    ComputeUtilities::ensureBuffer<dvec3>(V, numVec, solver->BufferManager());
    ComputeUtilities::ensureBuffer<idmat3>(
        M, static_cast<int>(matrix.size()), solver->BufferManager());

    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, matrix);

    sparseMatrixVectorOperator->SortMatrix(M);
    sparseMatrixVectorOperator->Multiply(V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), result);

    ASSERT_EQ(result.size(), numVec);

    std::vector<dvec3> expected(numVec, dvec3(0.0));

    for (auto& entry : matrix)
    {
        expected[entry.r] += entry.m * v[entry.c];
    }

    for (int i = 0; i < numVec; ++i)
    {
        SharedMath::ASSERT_DVEC3(result[i], expected[i]);
    }
}

TEST_F(TestSparseMatrixVector, MultiplyDuplicateEntries)
{
    const int numVec = 4;

    std::vector<dvec3> v = {
        dvec3(1, 2, 3),
        dvec3(2, 3, 4),
        dvec3(3, 4, 5),
        dvec3(4, 5, 6)
    };

    std::vector<idmat3> matrix;

    auto addEntry = [&](unsigned int row, unsigned int col, double scale)
    {
        idmat3 entry;
        entry.r = row;
        entry.c = col;
        entry.m = dmat3::identity * scale;
        matrix.push_back(entry);
    };

    addEntry(0, 1, 1.0);
    addEntry(0, 1, 2.0);
    addEntry(0, 1, 3.0);
    addEntry(0, 1, 4.0);

    addEntry(1, 2, 2.0);
    addEntry(1, 2, -1.0);
    addEntry(1, 2, 5.0);

    addEntry(3, 0, 2.0);
    addEntry(3, 0, 2.0);

    const std::string M = "duplicateMatrix";
    const std::string V = "duplicateVector";

    ComputeUtilities::ensureBuffer<dvec3>(V, numVec, solver->BufferManager());
    ComputeUtilities::ensureBuffer<idmat3>(
        M, static_cast<int>(matrix.size()), solver->BufferManager());

    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, matrix);

    sparseMatrixVectorOperator->SortMatrix(M);
    sparseMatrixVectorOperator->Multiply(V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), result);

    ASSERT_EQ(result.size(), numVec);

    std::vector<dvec3> expected(numVec, dvec3(0.0));

    for (auto& entry : matrix)
    {
        expected[entry.r] += entry.m * v[entry.c];
    }

    for (int i = 0; i < numVec; ++i)
    {
        SharedMath::ASSERT_DVEC3(result[i], expected[i]);
    }
}

TEST_F(TestSparseMatrixVector, CompactRanges)
{
    std::vector<idmat3> matrix(8);

    unsigned int rows[] = {3, 0, 9, 0, 2, 9, 0, 3};
    unsigned int cols[] = {0, 0, 1, 1, 0, 2, 2, 1};

    for (size_t i = 0; i < matrix.size(); ++i)
    {
        matrix[i].r = rows[i];
        matrix[i].c = cols[i];
        matrix[i].m = dmat3::identity;
    }

    const std::string MATRIX = "testMatrix";

    ComputeUtilities::ensureBuffer<idmat3>(
        MATRIX, static_cast<int>(matrix.size()), solver->BufferManager()
    );
    solver->BufferManager()->setData(MATRIX, matrix);

    sparseMatrixVectorOperator->SortMatrix(MATRIX);

    std::vector<rowrange> ranges;
    solver->BufferManager()->getData(
        sparseMatrixVectorOperator->GetRowRanges(), ranges
    );

    ASSERT_EQ(ranges.size(), 4);

    const std::vector<rowrange> expected = {
        {0, 0, 3},
        {2, 3, 4},
        {3, 4, 6},
        {9, 6, 8}
    };

    for (size_t i = 0; i < expected.size(); ++i)
    {
        EXPECT_EQ(ranges[i].row, expected[i].row) << "Range " << i;
        EXPECT_EQ(ranges[i].begin, expected[i].begin) << "Range " << i;
        EXPECT_EQ(ranges[i].end, expected[i].end) << "Range " << i;
    }
}

TEST_F(TestSparseMatrixVector, SortMatrix)
{
    std::vector<idmat3> matrix(6);

    unsigned int rows[] = {3, 1, 3, 0, 1, 2};
    unsigned int cols[] = {0, 2, 1, 0, 0, 1};
    double values[] = {10, 20, 30, 40, 50, 60};

    for (size_t i = 0; i < matrix.size(); ++i)
    {
        matrix[i].r = rows[i];
        matrix[i].c = cols[i];
        matrix[i].m = dmat3::identity * values[i];
    }

    const std::string MATRIX = "testMatrix";

    ComputeUtilities::ensureBuffer<idmat3>(
        MATRIX, matrix.size(), solver->BufferManager()
    );
    solver->BufferManager()->setData(MATRIX, matrix);

    sparseMatrixVectorOperator->SortMatrix(MATRIX);

    std::vector<unsigned int> sortedRows;
    solver->BufferManager()->getData(
        sparseMatrixVectorOperator->GetSortedRowIndices(), sortedRows
    );

    const std::vector<unsigned int> expectedRows = {0, 1, 1, 2, 3, 3};

    ASSERT_EQ(sortedRows.size(), expectedRows.size());
    EXPECT_EQ(sortedRows, expectedRows);

    std::vector<idmat3> sortedMatrix;
    solver->BufferManager()->getData(
        sparseMatrixVectorOperator->GetReorderedHessian(), sortedMatrix
    );

    const std::vector<unsigned int> expectedCols = {0, 2, 0, 1, 0, 1};
    const std::vector<double> expectedValues = {40, 20, 50, 60, 10, 30};

    ASSERT_EQ(sortedMatrix.size(), expectedRows.size());

    for (size_t i = 0; i < sortedMatrix.size(); ++i)
    {
        EXPECT_EQ(sortedMatrix[i].r, expectedRows[i]);
        EXPECT_EQ(sortedMatrix[i].c, expectedCols[i]);
        EXPECT_DOUBLE_EQ(sortedMatrix[i].m[0][0], expectedValues[i]);
    }
}




TEST_F(TestSparseMatrixVector, MultiplySmall){


    std::vector<dvec3> v(1);
    std::vector<idmat3> m(1);

    v[0] = dvec3(1,2,3);
    m[0].m = dmat3::identity * 2;
    m[0].r = 0;
    m[0].c = 0;


    std::string M = "testMatrix";
    std::string V = "testVector";

    ComputeUtilities::ensureBuffer<dvec3>(V, 1, solver->BufferManager());
    ComputeUtilities::ensureBuffer<idmat3>(M, 1, solver->BufferManager());
    
    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, m);

    sparseMatrixVectorOperator->SortMatrix(M);
    sparseMatrixVectorOperator->Multiply(V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), result);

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

    ComputeUtilities::ensureBuffer<dvec3>(V, 2, solver->BufferManager());
    ComputeUtilities::ensureBuffer<idmat3>(M, 2, solver->BufferManager());
    
    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, m);

    sparseMatrixVectorOperator->SortMatrix(M);
    sparseMatrixVectorOperator->Multiply(V);

    std::vector<dvec3> output;
    solver->BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), output);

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

    ComputeUtilities::ensureBuffer<dvec3>(V, matrixSize, solver->BufferManager());
    ComputeUtilities::ensureBuffer<idmat3>(M, matrixSize * matrixSize, solver->BufferManager());
    
    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, m);

    sparseMatrixVectorOperator->SortMatrix(M);
    sparseMatrixVectorOperator->Multiply(V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), result);

    for(int i = 0; i < matrixSize; i++){
        SharedMath::ASSERT_DVEC3(result[i], dvec3(i));
    }
}


TEST_F(TestSparseMatrixVector, MultiplyLarge){

    int matrixSize = 2;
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

    ComputeUtilities::ensureBuffer<dvec3>(V, matrixSize, solver->BufferManager());
    ComputeUtilities::ensureBuffer<idmat3>(M, matrixSize * matrixSize, solver->BufferManager());
    
    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, m);

    sparseMatrixVectorOperator->SortMatrix(M);
    sparseMatrixVectorOperator->Multiply(V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), result);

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

TEST_F(TestSparseMatrixVector, MultiplyTridiagonal)
{
    const int numElements = 10;

    std::vector<dvec3> v(numElements);
    std::vector<idmat3> m;

    // Construct the input vector.
    for (int i = 0; i < numElements; ++i)
    {
        v[i] = dvec3(i);
    }

    // Construct the block-tridiagonal matrix:
    //
    //  4I  -I   0   0  ...
    //  -I  4I  -I   0  ...
    //   0  -I  4I  -I  ...
    //   ...
    //
    // Each row has up to three nonzero blocks.
    for (int i = 0; i < numElements; ++i)
    {
        if (i > 0)
        {
            idmat3 entry;
            entry.r = i;
            entry.c = i - 1;
            entry.m = -dmat3::identity;

            m.push_back(entry);
        }

        {
            idmat3 entry;
            entry.r = i;
            entry.c = i;
            entry.m = 4.0 * dmat3::identity;

            m.push_back(entry);
        }

        if (i < numElements - 1)
        {
            idmat3 entry;
            entry.r = i;
            entry.c = i + 1;
            entry.m = -dmat3::identity;

            m.push_back(entry);
        }
    }

    const std::string M = "testTridiagonalMatrix";
    const std::string V = "testTridiagonalVector";

    ComputeUtilities::ensureBuffer<dvec3>(
        V, numElements, solver->BufferManager());

    ComputeUtilities::ensureBuffer<idmat3>(
        M, m.size(), solver->BufferManager());

    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, m);

    sparseMatrixVectorOperator->SortMatrix(M);
    // Compute HVP on the GPU.
    sparseMatrixVectorOperator->Multiply(V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(
        sparseMatrixVectorOperator->GetHVP(), result);

    // Compute the expected result on the CPU and compare.
    for (int row = 0; row < numElements; ++row)
    {
        dvec3 expected = 4.0 * v[row];

        if (row > 0)
        {
            expected -= v[row - 1];
        }

        if (row < numElements - 1)
        {
            expected -= v[row + 1];
        }

        SharedMath::ASSERT_DVEC3(result[row], expected);
    }
}
