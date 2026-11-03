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



TEST_F(TestSparseMatrixVector, MultiplyLargeDense)
{
    const int numVec = 2;

    std::vector<dvec3> v(numVec);
    std::vector<idmat3> matrix;

    for (int i = 0; i < numVec; ++i)
    {
        v[i] = dvec3(1);
    }

    // Build a dense matrix with deterministic block values.
    for (int row = 0; row < numVec; ++row)
    {
        for (int col = 0; col < numVec; ++col)
        {
            idmat3 entry;
            entry.r = row;
            entry.c = col;

            
            entry.m = dmat3::identity;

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

    SortedMatrixPointer largeDenseSorted("testLargeDenseSortedMatrix");
    sparseMatrixVectorOperator->SortMatrix(M, largeDenseSorted);
    sparseMatrixVectorOperator->Multiply(largeDenseSorted, V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(
        sparseMatrixVectorOperator->GetHVP(), result);

    std::vector<idmat3> gpuMat;
    solver->bufferManager->getData(largeDenseSorted.matrix, gpuMat);
    std::vector<dvec3> gpuVec;
    solver->bufferManager->getData(V, gpuVec);
    
    const auto& expected = sparseMatrixVectorOperator->CpuMultiply(gpuMat, gpuVec);

    for(int i = 0; i < expected.size(); i++){
        SharedMath::ASSERT_DVEC3(expected[i], result[i]);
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
    addEntry(1, 5, 3.0);
    addEntry(2, 0, 4.0);
    addEntry(2, 5, 5.0);
    addEntry(3, 5, 5.0);
    addEntry(4, 5, 5.0);
    addEntry(5, 0, 6.0);
    addEntry(5, 5, 7.0);

    const std::string M = "boundaryMatrix";
    const std::string V = "boundaryVector";

    ComputeUtilities::ensureBuffer<dvec3>(V, numVec, solver->BufferManager());
    ComputeUtilities::ensureBuffer<idmat3>(
        M, static_cast<int>(matrix.size()), solver->BufferManager());

    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, matrix);

    SortedMatrixPointer boundarySorted("testBoundarySorted");
    sparseMatrixVectorOperator->SortMatrix(M, boundarySorted);
    sparseMatrixVectorOperator->Multiply(boundarySorted, V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), result);

    ASSERT_EQ(result.size(), numVec);


    std::vector<idmat3> gpuMat;
    solver->bufferManager->getData(boundarySorted.matrix, gpuMat);
    std::vector<dvec3> gpuVec;
    solver->bufferManager->getData(V, gpuVec);
    
    const auto& expected = sparseMatrixVectorOperator->CpuMultiply(gpuMat, gpuVec);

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
    addEntry(2, 2, 5.0);
    addEntry(3, 3, 5.0);

    addEntry(3, 0, 2.0);
    addEntry(3, 0, 2.0);

    const std::string M = "duplicateMatrix";
    const std::string V = "duplicateVector";

    ComputeUtilities::ensureBuffer<dvec3>(V, numVec, solver->BufferManager());
    ComputeUtilities::ensureBuffer<idmat3>(
        M, static_cast<int>(matrix.size()), solver->BufferManager());

    solver->BufferManager()->setData(V, v);
    solver->BufferManager()->setData(M, matrix);

    SortedMatrixPointer sortedMatrix("sortedMatrixTests");
    sparseMatrixVectorOperator->SortMatrix(M, sortedMatrix);
    sparseMatrixVectorOperator->Multiply(sortedMatrix, V);

    std::vector<dvec3> result;
    solver->BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), result);

    ASSERT_EQ(result.size(), numVec);

    std::vector<idmat3> gpuMat;
    solver->bufferManager->getData(sortedMatrix.matrix, gpuMat);
    std::vector<dvec3> gpuVec;
    solver->bufferManager->getData(V, gpuVec);
    
    const auto& expected = sparseMatrixVectorOperator->CpuMultiply(gpuMat, gpuVec);

    for (int i = 0; i < numVec; ++i)
    {
        SharedMath::ASSERT_DVEC3(result[i], expected[i]);
    }
}

/*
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

    SortedMatrixPointer sortedMatrix("sortedMatrixTests");
    sparseMatrixVectorOperator->SortMatrix(MATRIX, sortedMatrix);

    std::vector<rowrange> ranges;
    solver->BufferManager()->getData(
        sortedMatrix.rowRanges, ranges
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

    SortedMatrixPointer sortedMatrix("sortedMatrixTests");
    sparseMatrixVectorOperator->SortMatrix(MATRIX, sortedMatrix);

    

    std::vector<idmat3> sortedMatrixOut;
    solver->BufferManager()->getData(
        sortedMatrix.matrix, sortedMatrixOut
    );

    const std::vector<unsigned int> expectedCols = {0, 2, 0, 1, 0, 1};
    const std::vector<double> expectedValues = {40, 20, 50, 60, 10, 30};

    for (size_t i = 0; i < sortedMatrixOut.size(); ++i)
    {
        EXPECT_DOUBLE_EQ(sortedMatrixOut[i].m[0][0], expectedValues[i]);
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

    SortedMatrixPointer sortedMatrix("sortedMatrixTests");
    sparseMatrixVectorOperator->SortMatrix(M, sortedMatrix);
    sparseMatrixVectorOperator->Multiply(sortedMatrix, V);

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

    SortedMatrixPointer sortedMatrix("sortedMatrixTests");
    sparseMatrixVectorOperator->SortMatrix(M, sortedMatrix);
    sparseMatrixVectorOperator->Multiply(sortedMatrix, V);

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

    SortedMatrixPointer sortedMatrix("sortedMatrixTests");
    sparseMatrixVectorOperator->SortMatrix(M, sortedMatrix);
    sparseMatrixVectorOperator->Multiply(sortedMatrix, V);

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

    SortedMatrixPointer sortedMatrix("sortedMatrixTests");
    sparseMatrixVectorOperator->SortMatrix(M, sortedMatrix);
    sparseMatrixVectorOperator->Multiply(sortedMatrix, V);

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

    SortedMatrixPointer sortedMatrix("sortedMatrixTests");
    sparseMatrixVectorOperator->SortMatrix(M, sortedMatrix);
    // Compute HVP on the GPU.
    sparseMatrixVectorOperator->Multiply(sortedMatrix, V);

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

TEST_F(TestSparseMatrixVector, CanSortDiagonal)
{
    const unsigned int numRows = 4;

    // Construct an arbitrary diagonal matrix.
    std::vector<idmat3> matrix;

    for (unsigned int i = 0; i < numRows; ++i)
    {
        idmat3 entry;
        entry.r = i;
        entry.c = i;
        entry.m = dmat3::identity * (i + 1.0);
        matrix.push_back(entry);
    }

    const std::string M = "diagonalMatrix";

    ComputeUtilities::ensureBuffer<idmat3>(
        M, static_cast<int>(matrix.size()), solver->BufferManager());

    solver->BufferManager()->setData(M, matrix);

    // Sort the matrix.
    SortedMatrixPointer sortedMatrix("sortedDiagonalMatrix");
    sparseMatrixVectorOperator->SortMatrix(M, sortedMatrix);

    // Retrieve the sorted matrix and row ranges.
    std::vector<idmat3> sortedEntries;
    std::vector<range> ranges;

    solver->BufferManager()->getData(sortedMatrix.matrix, sortedEntries);
    solver->BufferManager()->getData(sortedMatrix.rowRanges, ranges);

    // Verify that all entries are preserved.
    ASSERT_EQ(sortedEntries.size(), matrix.size());

    // Every row should contain exactly one diagonal entry.
    ASSERT_EQ(ranges.size(), numRows);

    for (unsigned int i = 0; i < numRows; ++i)
    {
        EXPECT_EQ(sortedEntries[i].r, i);
        EXPECT_EQ(sortedEntries[i].c, i);

        SharedMath::ASSERT_DMAT3(sortedEntries[i].m, matrix[i].m);

        EXPECT_EQ(ranges[i].key, i);
        EXPECT_EQ(ranges[i].start, i);
        EXPECT_EQ(ranges[i].end, i + 1);
    }
}
*/