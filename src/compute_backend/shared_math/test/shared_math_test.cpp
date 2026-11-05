#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "shread_math.h"
#include "test_context.h"

#include <gtest/gtest.h>
#include <memory>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>

class SharedMathTest : public ::testing::Test{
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


TEST_F(SharedMathTest, TestFlattenMatrices)
{
    const auto& bm = bufferManager.get();

    // ------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------

    // Generate row-major matrix containing 1 ... N*N.
    auto makeExpected = [](int size)
    {
        std::vector<double> expected(size * size);

        for (int i = 0; i < size * size; ++i)
            expected[i] = i + 1;

        return expected;
    };

    // Construct a column-major dmat3 from a block in a row-major matrix.
    auto makeBlock = [](
        const std::vector<double>& data,
        int matrixWidth,
        int blockRow,
        int blockCol)
    {
        const int rowOffset = blockRow * 3;
        const int colOffset = blockCol * 3;

        return dmat3(
            dvec3(
                data[(rowOffset + 0) * matrixWidth + colOffset + 0],
                data[(rowOffset + 1) * matrixWidth + colOffset + 0],
                data[(rowOffset + 2) * matrixWidth + colOffset + 0]
            ),
            dvec3(
                data[(rowOffset + 0) * matrixWidth + colOffset + 1],
                data[(rowOffset + 1) * matrixWidth + colOffset + 1],
                data[(rowOffset + 2) * matrixWidth + colOffset + 1]
            ),
            dvec3(
                data[(rowOffset + 0) * matrixWidth + colOffset + 2],
                data[(rowOffset + 1) * matrixWidth + colOffset + 2],
                data[(rowOffset + 2) * matrixWidth + colOffset + 2]
            )
        );
    };

    // Construct a dmat3x2x2 from a row-major matrix.
    auto makeDmat3x2x2 = [&](const std::vector<double>& data)
    {
        dmat3x2x2 result;

        result.m00 = makeBlock(data, 6, 0, 0);
        result.m01 = makeBlock(data, 6, 0, 1);
        result.m10 = makeBlock(data, 6, 1, 0);
        result.m11 = makeBlock(data, 6, 1, 1);

        return result;
    };

    // Construct a dmat3x4x4 from a row-major matrix.
    auto makeDmat3x4x4 = [&](const std::vector<double>& data)
    {
        dmat3x4x4 result;

        dmat3* blocks[4][4] = {
            { &result.m00, &result.m01, &result.m02, &result.m03 },
            { &result.m10, &result.m11, &result.m12, &result.m13 },
            { &result.m20, &result.m21, &result.m22, &result.m23 },
            { &result.m30, &result.m31, &result.m32, &result.m33 }
        };

        for (int br = 0; br < 4; ++br)
        {
            for (int bc = 0; bc < 4; ++bc)
            {
                *blocks[br][bc] = makeBlock(data, 12, br, bc);
            }
        }

        return result;
    };

    // Compare actual output against expected row-major data.
    auto expectEqual = [](
        const std::vector<double>& actual,
        const std::vector<double>& expected)
    {
        ASSERT_EQ(actual.size(), expected.size());

        for (size_t i = 0; i < expected.size(); ++i)
        {
            EXPECT_DOUBLE_EQ(actual[i], expected[i])
                << "Mismatch at index " << i;
        }
    };


    // ------------------------------------------------------------
    // Generate expected matrices
    // ------------------------------------------------------------

    const auto expected3 = makeExpected(3);
    const auto expected6 = makeExpected(6);
    const auto expected12 = makeExpected(12);


    // ------------------------------------------------------------
    // Construct input matrices
    // ------------------------------------------------------------

    dmat3 input3 = makeBlock(expected3, 3, 0, 0);

    dmat3x2x2 input6 = makeDmat3x2x2(expected6);

    dmat3x4x4 input12 = makeDmat3x4x4(expected12);


    // ------------------------------------------------------------
    // Upload input buffers
    // ------------------------------------------------------------

    const std::string kIN_DMAT3 = "testFlatteningDmat3Vec";
    const std::string kIN_DMAT3x2x2 = "testFlatteningDmat3x2x2Vec";
    const std::string kIN_DMAT3x4x4 = "testFlatteningDmat3x4x4Vec";

    ComputeUtilities::ensureBuffer<dmat3>(kIN_DMAT3, 1, bm);
    ComputeUtilities::ensureBuffer<dmat3x2x2>(kIN_DMAT3x2x2, 1, bm);
    ComputeUtilities::ensureBuffer<dmat3x4x4>(kIN_DMAT3x4x4, 1, bm);

    bm->setData(kIN_DMAT3, std::vector<dmat3>{input3});
    bm->setData(kIN_DMAT3x2x2, std::vector<dmat3x2x2>{input6});
    bm->setData(kIN_DMAT3x4x4, std::vector<dmat3x4x4>{input12});


    // ------------------------------------------------------------
    // Allocate output buffers
    // ------------------------------------------------------------

    const std::string kOUT_DMAT3 = "testFlatDmat3Out";
    const std::string kOUT_DMAT3x2x2 = "testFlatDmat3x2x2Out";
    const std::string kOUT_DMAT3x4x4 = "testFlatDmat3x4x4Out";

    ComputeUtilities::ensureBuffer<double>(kOUT_DMAT3, 9, bm);
    ComputeUtilities::ensureBuffer<double>(kOUT_DMAT3x2x2, 36, bm);
    ComputeUtilities::ensureBuffer<double>(kOUT_DMAT3x4x4, 144, bm);


    // ------------------------------------------------------------
    // Dispatch shader
    // ------------------------------------------------------------

    DispatchConfig config(1);

    config.Buffer(kIN_DMAT3);
    config.Buffer(kIN_DMAT3x2x2);
    config.Buffer(kIN_DMAT3x4x4);

    config.Buffer(kOUT_DMAT3);
    config.Buffer(kOUT_DMAT3x2x2);
    config.Buffer(kOUT_DMAT3x4x4);

    computeDispatcher->Dispatch("test_flattening.comp", config);


    // ------------------------------------------------------------
    // Retrieve output
    // ------------------------------------------------------------

    std::vector<double> out3;
    std::vector<double> out6;
    std::vector<double> out12;

    bm->getData(kOUT_DMAT3, out3);
    bm->getData(kOUT_DMAT3x2x2, out6);
    bm->getData(kOUT_DMAT3x4x4, out12);


    // ------------------------------------------------------------
    // Verify row-major flattening
    // ------------------------------------------------------------

    expectEqual(out3, expected3);
    expectEqual(out6, expected6);
    expectEqual(out12, expected12);
}


namespace SharedMathEigen {

    template <int N, typename Array>
    static inline void project_to_psd(Array& flatM)
    {
        Eigen::Matrix<double, N, N, Eigen::RowMajor> A;

        for (int row = 0; row < N; ++row)
        {
            for (int col = 0; col < N; ++col)
                A(row, col) = flatM[row * N + col];
        }

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, N, N>> solver(A);

        if (solver.info() != Eigen::Success)
            return;

        Eigen::Vector<double, N> eigenvalues =
            solver.eigenvalues().cwiseMax(0.0);

        Eigen::Matrix<double, N, N> projected =
            solver.eigenvectors() *
            eigenvalues.asDiagonal() *
            solver.eigenvectors().transpose();

        for (int row = 0; row < N; ++row)
        {
            for (int col = 0; col < N; ++col)
                flatM[row * N + col] = projected(row, col);
        }
    }

    static inline void project_to_psd_3x3(
        std::array<double, 9>& flatM)
    {
        project_to_psd<3>(flatM);
    }

    static inline void project_to_psd_3x2x2(
        std::array<double, 36>& flatM)
    {
        project_to_psd<6>(flatM);
    }

    static inline void project_to_psd_3x4x4(
        std::array<double, 144>& flatM)
    {
        project_to_psd<12>(flatM);
    }

}


TEST_F(SharedMathTest, TestPSD3x3)
{
    dmat3 mat;

    mat = dmat3(
        dvec3(1,2,3),
        dvec3(2,1,2),
        dvec3(3,2,3)
    );


    // Flatten input.
    std::array<double, 9> flatM;
    SharedMath::flatten_dmat3(mat, flatM);

    // Create two copies.
    std::array<double, 9> actual = flatM;
    std::array<double, 9> expected = flatM;

    // Run both implementations.
    SharedMath::project_to_psd_3x3(actual);
    SharedMathEigen::project_to_psd_3x3(expected);

    // Compare results.
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            EXPECT_NEAR(
                actual[row * 3 + col],
                expected[row * 3 + col],
                1e-10
            );
        }
    }

    // Verify symmetry.
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            EXPECT_NEAR(
                actual[row * 3 + col],
                actual[col * 3 + row],
                1e-12
            );
        }
    }

    // Verify positive semidefiniteness.
    Eigen::Matrix3d result;

    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
            result(row, col) = actual[row * 3 + col];

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(result);

    ASSERT_EQ(solver.info(), Eigen::Success);

    EXPECT_GE(solver.eigenvalues().minCoeff(), -1e-10);
}


