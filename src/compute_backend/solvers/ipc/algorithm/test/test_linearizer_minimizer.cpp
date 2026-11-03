#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "hessian_module.h"
#include "linearizer.h"
#include "double_math.h"
#include "ipc_solver.h"
#include "logging.h"
#include "opengl_context.h"
#include "shared_test.h"
#include "sparse_matrix_vector.h"
#include "test_context.h"
#include <cmath>
#include <gtest/gtest.h>
#include <memory>
#include <stdexcept>
#include <unordered_set>
#include <vector>


class LinearEquation{
public:
    LinearEquation(const std::vector<idmat3> A, const std::vector<dvec3> rhs, HessianModule* hmodule){
        this->originalA = A;
        this->originalRhs = rhs;

        this->originalInvDiag = hmodule->CpuInverseDiagonal(A);
        this->originalLU = hmodule->CpuLUFactorize(A);


    }

public:
    
    const std::vector<dvec3> OriginalRhs() const{
        return originalRhs;
    }


    const std::vector<idmat3> OriginalA() const{
        return originalA;
    }

    const std::vector<idmat3> OriginalInvDiag() const{
        return originalInvDiag;
    }

    const std::vector<idmat3> OriginalLU() const{
        return originalLU;
    }

private:


private:

    std::vector<idmat3> originalA;
    std::vector<idmat3> originalInvDiag;
    std::vector<idmat3> originalLU;
    std::vector<dvec3> originalRhs;
};

class GpuLinearEquation{
public:
    GpuLinearEquation(const GpuLinearEquation&) = delete;

    GpuLinearEquation(const LinearEquation& linearEquation, SparseMatrixVector* spmv){

        this->originalLe = &linearEquation;

        if(
            !isValidMatrix(originalLe->OriginalA()) ||
            !isValidMatrix(originalLe->OriginalInvDiag()) ||
            !isValidMatrix(originalLe->OriginalLU())
        ){
            throw std::runtime_error("Invalid matrix for gpu");
        }

        int numRhs = linearEquation.OriginalRhs().size();
        ComputeUtilities::ensureBuffer<dvec3>(GPU_RHS, linearEquation.OriginalRhs().size(), spmv->BufferManager());
        spmv->BufferManager()->setData(GPU_RHS, linearEquation.OriginalRhs());

        std::string onGpuMat;


        onGpuMat = UploadToGpu(linearEquation.OriginalA(), spmv->BufferManager());
        spmv->SortMatrix(onGpuMat, gpuA);
        if(!ValidateGpuSortedMatrix(GetSortedA(), spmv->BufferManager())){
            throw std::runtime_error("sorted matrix A is invalid");
        }

        onGpuMat = UploadToGpu(linearEquation.OriginalInvDiag(), spmv->BufferManager());
        spmv->SortMatrix(onGpuMat, gpuInvDiag);
        if(!ValidateGpuSortedMatrix(GetSortedInvDiag(), spmv->BufferManager())){
            throw std::runtime_error("sorted matrix IDG is invalid");
        }

        // note: bug: fixed: calling sort here modifies the previous buffer's ranges
        GpuLinearEquation::ValidateGpuSortedMatrix(GetSortedA(), spmv->BufferManager());

        onGpuMat = UploadToGpu(linearEquation.OriginalLU(), spmv->BufferManager());
        spmv->SortMatrix(onGpuMat, gpuLu);
        if(!ValidateGpuSortedMatrix(GetSortedLU(), spmv->BufferManager())){
            throw std::runtime_error("sorted matrix LU is invalid");
        }

        LOG_INFO() << "Valid gpu matrices constructed";

    }

    const SortedMatrixPointer& GetSortedA() const{
        return gpuA;
    }


    const SortedMatrixPointer& GetSortedInvDiag() const{
        return gpuInvDiag;
    }


    const SortedMatrixPointer& GetSortedLU() const{
        return gpuLu;
    }

    const std::string& GetRHS() const{
        return GPU_RHS;
    }

    static bool ValidateGpuSortedMatrix(const SortedMatrixPointer& sMatrix, ComputeBufferManager* bm){
        
        std::vector<idmat3> entries;
        bm->getData(sMatrix.matrix, entries);


        std::vector<range> rowRanges;
        bm->getData(sMatrix.rowRanges, rowRanges);

        int sumRanges = 0;

        for(const auto& r : rowRanges){
            int begin = r.start;
            int end = r.end;
            int key = r.key;

            for(int i = begin; i < end; i++){
                const auto& entry = entries[i];
                if(entry.r != key){
                    throw std::runtime_error("range contains wrong row index");
                }
            }

            sumRanges += (end - begin);

        }

        if(sumRanges != entries.size()){
            throw std::runtime_error("invalid sum ranges");
        }

        return true;
    }

private:

    std::string UploadToGpu(const std::vector<idmat3>& mat, ComputeBufferManager* bm){
        const std::string kTMP_MAT = "GpuLinearEquationTmpMatrix";
        ComputeUtilities::ensureBuffer<idmat3>(kTMP_MAT, mat.size(), bm);
        bm->setData(kTMP_MAT, mat);
        return kTMP_MAT;
    }

    bool isValidMatrix(const std::vector<idmat3>& matrix){
        std::unordered_set<std::uint64_t> matrixKeys;

        for(const auto& h : matrix){
            const std::uint64_t key =
                (static_cast<std::uint64_t>(h.r) << 32) |
                static_cast<std::uint64_t>(h.c);

            if (!matrixKeys.insert(key).second) {
                LOG_ERROR()
                    << "[HessianModule::CpuLU] "
                    << "Duplicate matrix entry (" << h.r << ", " << h.c << ")";
                return false;
            }

        }

        return true;
    }
    
    

private:

    SortedMatrixPointer gpuA = SortedMatrixPointer("sortedGpuAMatrix");
    SortedMatrixPointer gpuInvDiag = SortedMatrixPointer("sortedGpuInvDiagonalMatrix");
    SortedMatrixPointer gpuLu = SortedMatrixPointer("sortedGpuLuMatrix");

    std::string GPU_RHS = "linearEquationGpuRHS";

    const LinearEquation* originalLe;
};

class TestConjugateMinimizer : public ::testing::Test{
public:

    std::unique_ptr<Application> app;
    std::unique_ptr<TestContext> ctx;

    std::unique_ptr<ConjugateGradientMinimizer> minimizer;
    std::unique_ptr<HessianModule> hmodule;
    std::unique_ptr<SparseMatrixVector> spmvOperator;
    std::unique_ptr<IpcSolver> solver;
    
    double kTol = 1e-5;



protected:
    void SetUp() override{
        app = std::make_unique<Application>();
        ctx = std::make_unique<TestContext>(app.get());
        solver = std::make_unique<IpcSolver>(ctx.get());

        minimizer = std::make_unique<ConjugateGradientMinimizer>(solver.get());
        hmodule = std::make_unique<HessianModule>(solver.get());
        spmvOperator = std::make_unique<SparseMatrixVector>(solver.get());
    }

    std::vector<idmat3> GetTridiagonal(int numRhs, dmat3 diagonal, dmat3 offdiagonal)
    {
        std::vector<idmat3> m;

        for (int i = 0; i < numRhs; i++)
        {
            // Lower diagonal
            if (i > 0)
            {
                idmat3 Mij;
                Mij.r = i;
                Mij.c = i - 1;
                Mij.m = offdiagonal;

                m.push_back(Mij);
            }

            // Main diagonal
            {
                idmat3 Mij;
                Mij.r = i;
                Mij.c = i;
                Mij.m = diagonal;

                m.push_back(Mij);
            }

            // Upper diagonal
            if (i < numRhs - 1)
            {
                idmat3 Mij;
                Mij.r = i;
                Mij.c = i + 1;
                Mij.m = offdiagonal;

                m.push_back(Mij);
            }
        }

        return m;
    }

    std::vector<idmat3> GetDiagonal(int numRhs, dmat3 value)
    {
        std::vector<idmat3> m;

        for (int i = 0; i < numRhs; i++)
        {
            

            // Main diagonal
            {
                idmat3 Mij;
                Mij.r = i;
                Mij.c = i;
                Mij.m = value;

                m.push_back(Mij);
            }

            
        }

        return m;
    }


    std::vector<dvec3> GetRhs(int numRhs, dvec3 value)
    {
        std::vector<dvec3> v;

        for (int i = 0; i < numRhs; i++)
        {
            

           v.push_back(value);

            
        }

        return v;
    }


    std::vector<dvec3> jacobiIterate(
        std::vector<dvec3> jx,
        std::vector<idmat3> invDiag,
        std::vector<idmat3> lu,
        std::vector<dvec3> rhs)
    {
        const std::size_t n = rhs.size();

        assert(jx.size() == n);

        std::vector<dvec3> newJx(n, dvec3(0.0));

        for (std::size_t i = 0; i < n; ++i) {
            dvec3 sum(0.0);

            // Compute the off-diagonal contribution.
            for (auto& entry : lu) {
                if (entry.r == static_cast<int>(i) &&
                    entry.c != static_cast<int>(i)) {
                    sum += entry.m * jx[entry.c];
                }
            }

            // x_i^(k+1) = D_i^(-1) * (b_i - sum_{j != i} A_ij * x_j^(k))
            bool foundDiagonal = false;

            for (auto& entry : invDiag) {
                //LOG_DEBUG() << entry.r << " " << entry.c;
                if (entry.r == static_cast<int>(i) &&
                    entry.c == static_cast<int>(i)) {
                    newJx[i] = entry.m * (rhs[i] - sum);
                    foundDiagonal = true;
                    break;
                }
            }

            if(!foundDiagonal){
                LOG_ERROR() << "Missing inverse diagonal block";
            }
        }

        return newJx;
    }

    

    bool HasConvergedCPU(
        const std::vector<idmat3>& A,
        const std::vector<dvec3>& dx,
        const std::vector<dvec3>& rhs,
        double tolerance,
        double* infNormOut = nullptr,
        std::vector<dvec3>* outSpmv = nullptr
    )
    {
        if (dx.size() != rhs.size())
        {
            LOG_ERROR()
                << "[CPU HasConverged] DX size (" << dx.size()
                << ") differs from RHS size (" << rhs.size() << ")";

            return false;
        }

        const std::size_t n = rhs.size();

        std::vector<dvec3> cpuMultiplyResult = spmvOperator->CpuMultiply(A, dx);

        std::vector<dvec3> residual(n, dvec3(0.0));

        for(int i = 0; i < rhs.size(); i++){
            residual[i] = rhs[i] - cpuMultiplyResult[i];
        }

        if(outSpmv != nullptr){
            *outSpmv = cpuMultiplyResult;
        }

        // Match ComputeUtilities::MaxLengthDvec3:
        // maximum Euclidean length of any residual block.
        double currentInfNorm = 0.0;

        for (std::size_t i = 0; i < n; ++i)
        {
            const double residualLength = length(residual[i]);

            if (!std::isfinite(residualLength))
            {
                LOG_ERROR()
                    << "[CPU HasConverged] Non-finite residual at row " << i;

                if (infNormOut != nullptr)
                    *infNormOut = std::numeric_limits<double>::infinity();

                return false;
            }

            currentInfNorm = std::max(currentInfNorm, residualLength);
        }

        LOG_INFO() << "Cpu convergence check residual= " << currentInfNorm;

        if (infNormOut != nullptr)
            *infNormOut = currentInfNorm;

        return currentInfNorm <= tolerance;
    }


    void TearDown() override{
        

    }

};


TEST_F(TestConjugateMinimizer, TestGpuData){

    int numRhs = 10;
    const auto& mat = GetTridiagonal(numRhs, dmat3::identity, -dmat3::identity);
    const auto& rhs = GetRhs(numRhs, dvec3::one);

    LinearEquation leq = LinearEquation(mat, rhs, hmodule.get());
    GpuLinearEquation gleq = GpuLinearEquation(leq, spmvOperator.get());


}

TEST_F(TestConjugateMinimizer, TestIdentityLineq){

    ComputeBufferManager* bm = solver->BufferManager();

    int numElements = 10;

    std::vector<idmat3> m = GetDiagonal(numElements, dmat3::identity);
    std::vector<dvec3> b = GetRhs(numElements, dvec3::one);

    

    LinearEquation data = LinearEquation(m, b, hmodule.get());

    GpuLinearEquation gData = GpuLinearEquation(data, spmvOperator.get());
    
    minimizer->Solve(gData.GetSortedA().matrix, gData.GetRHS());

    std::vector<dvec3> solution;
    bm->getData(minimizer->GetDX(), solution);


    for(int i = 0; i < numElements; i++){
        SharedMath::ASSERT_DVEC3(solution[i], dvec3::one);
    }


}

TEST_F(TestConjugateMinimizer, TestTridiagonalLineq){

    ComputeBufferManager* bm = solver->BufferManager();

    int numElements = 10;

    std::vector<idmat3> m = GetTridiagonal(
        numElements,
        4.0 * dmat3::identity,
        -1.0 * dmat3::identity
    );
    std::vector<dvec3> b = GetRhs(numElements, dvec3::one);

    LinearEquation data = LinearEquation(m, b, hmodule.get());
    GpuLinearEquation gpuData(data, spmvOperator.get());
    GpuLinearEquation::ValidateGpuSortedMatrix(gpuData.GetSortedA(), solver->BufferManager());

    unsigned int iterations;
    double tolerance = 1e-8;

    minimizer->SolveFused(gpuData.GetSortedA().matrix, gpuData.GetRHS(), tolerance, 100, &iterations);

    ASSERT_GT(iterations, 0);
    ASSERT_LE(iterations, 100);

    std::vector<dvec3> solution;
    bm->getData(minimizer->GetDX(), solution);

    ASSERT_EQ(solution.size(), numElements);

    double residual = 0.0;
    const bool converged = HasConvergedCPU(
        m,
        solution,
        b,
        tolerance,
        &residual
    );

    EXPECT_TRUE(converged);
    EXPECT_LE(residual, tolerance);
    EXPECT_GT(residual, 0.0);


}


TEST_F(TestConjugateMinimizer, MathchCpuConvergenceResidual){
    bool verbose = false;

    int numRhs = 10;
    const auto& mat = GetTridiagonal(numRhs, dmat3::identity * 4, -dmat3::identity);
    const auto& rhs = GetRhs(numRhs, dvec3::one);

    LinearEquation le = LinearEquation(mat, rhs, hmodule.get());
    GpuLinearEquation gle = GpuLinearEquation(le, spmvOperator.get());
    GpuLinearEquation::ValidateGpuSortedMatrix(gle.GetSortedA(), solver->BufferManager());

    int maxIters = 20;

    std::vector<dvec3> jx(numRhs, dvec3::zero);

    double kConverged = 1e-5;
    double gResidual;
    double cResidual;

    std::vector<idmat3> gpuA;
    solver->bufferManager->getData(gle.GetSortedA().matrix, gpuA);

    std::vector<idmat3> gpuInvDiag;
    solver->bufferManager->getData(gle.GetSortedInvDiag().matrix, gpuInvDiag);

    std::vector<idmat3> gpuLU;
    solver->bufferManager->getData(gle.GetSortedLU().matrix, gpuLU);

    std::vector<dvec3> gpuRHS;
    solver->bufferManager->getData(gle.GetRHS(), gpuRHS);

    ASSERT_EQ(spmvOperator->BufferManager(), solver->BufferManager());


    for(int i = 0; i < maxIters; i++){
        jx = jacobiIterate(jx, gpuInvDiag, gpuLU, gpuRHS);

        std::string JX = "kTmpJxTestGpuConvergence";
        ComputeUtilities::ensureBuffer<dvec3>(JX, numRhs, solver->BufferManager());
        solver->BufferManager()->setData(JX, jx);

        std::vector<dvec3> cpuSpmv;
        const bool convergedCPU = HasConvergedCPU(
            gpuA,
            jx,
            gpuRHS,
            kConverged,
            &cResidual,
            &cpuSpmv
        );

            GpuLinearEquation::ValidateGpuSortedMatrix(gle.GetSortedA(), solver->BufferManager());

            std::vector<dvec3> gpuSpmv;
            const bool convergedGpu = minimizer->HasConverged(
                gle.GetSortedA(),
                JX,
                gle.GetRHS(),
                kConverged,
                &gResidual,
                &gpuSpmv
            );

        ASSERT_EQ(convergedCPU, convergedGpu);
        ASSERT_EQ(cpuSpmv.size(), gpuSpmv.size());
        
        std::string msg = "Gpu Cpu SpMV mismatch";
        for(int i = 0; i < cpuSpmv.size(); i++){
            SharedMath::ASSERT_DVEC3(cpuSpmv[i], gpuSpmv[i], 1e-8, &msg);
        }

        ASSERT_NEAR(gResidual, cResidual, 1e-8);

        LOG_INFO() << "iteration=" << i << " gresidual=" << gResidual << ", cresidual=" << cResidual;
        

        
        if(convergedCPU){
            break;
        }

    }

    ASSERT_LE(cResidual, kConverged);
    ASSERT_GT(cResidual, 0.0);

    if(verbose){
        ASSERT_FALSE(verbose);
    }
}

TEST_F(TestConjugateMinimizer, TestJacobiSolve){

    ComputeBufferManager* bm = solver->BufferManager();

    int numElements = 10;

    std::vector<idmat3> m = GetTridiagonal(
        numElements,
        4.0 * dmat3::identity,
        -1.0 * dmat3::identity
    );
    std::vector<dvec3> b = GetRhs(numElements, dvec3::one);

    LinearEquation data = LinearEquation(m, b, hmodule.get());
    GpuLinearEquation gpuData(data, spmvOperator.get());
    GpuLinearEquation::ValidateGpuSortedMatrix(gpuData.GetSortedA(), solver->BufferManager());

    unsigned int iterations;
    double tolerance = 1e-8;

    // use unsorted data as this is external api
    std::string MAT = "testJacobiSolveM";
    std::string MAT_ID = "testJacobiSolveID";
    std::string MAT_LU = "testJacobiSolveLU";
    ComputeUtilities::ensureBuffer<idmat3>(MAT, data.OriginalA().size(), bm);
    ComputeUtilities::ensureBuffer<idmat3>(MAT_ID, data.OriginalInvDiag().size(), bm);
    ComputeUtilities::ensureBuffer<idmat3>(MAT_LU, data.OriginalLU().size(), bm);
    bm->setData(MAT, data.OriginalA());
    bm->setData(MAT_ID, data.OriginalInvDiag());
    bm->setData(MAT_LU, data.OriginalLU());

    minimizer->SolveJacobi(
        MAT,
        MAT_ID,
        MAT_LU,
        gpuData.GetRHS(),
        tolerance,
        100,
        &iterations,
        true
    );

    ASSERT_GT(iterations, 0);
    ASSERT_LE(iterations, 100);

    std::vector<dvec3> solution;
    bm->getData(minimizer->GetDX(), solution);

    ASSERT_EQ(solution.size(), numElements);

    double residual = 0.0;
    const bool converged = HasConvergedCPU(
        m,
        solution,
        b,
        tolerance,
        &residual
    );

    EXPECT_TRUE(converged);
    EXPECT_LE(residual, tolerance);
    EXPECT_GT(residual, 0.0);


}