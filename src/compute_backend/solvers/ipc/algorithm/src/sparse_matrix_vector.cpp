#include "sparse_matrix_vector.h"
#include "base_algorithm.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "logging.h"
#include <string>


SparseMatrixVector::SparseMatrixVector(IpcSolver* solver) : BaseAlgorithm(solver){
}

void SparseMatrixVector::SortMatrix(const std::string& MATRIX, SortedMatrixPointer& targetPointer){

    startComputeDuration();


    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();
    
    int numHessianEntries = bm->NumElements(MATRIX);

    if(numHessianEntries <= 0){
        ComputeUtilities::ensureBuffer<idmat3>(targetPointer.matrix, 0, bm);
        ComputeUtilities::ensureBuffer<range>(targetPointer.rowRanges, 0, bm);
        return;
    }

    std::string kTMP_COLUMNS = "SpMVtmpColumnIds";

    // copy row indices
    ComputeUtilities::ensureBuffer<unsigned int>(kTMP_COLUMNS, numHessianEntries, bm);

    DispatchConfig copyColumnIdxConfig(numHessianEntries);
    copyColumnIdxConfig.Buffer(MATRIX);
    copyColumnIdxConfig.Buffer(kTMP_COLUMNS);
    copyColumnIdxConfig.Uniform("numHessianEntries", (unsigned int)numHessianEntries);
    Dispatcher()->Dispatch("copy_hvp_row.comp", copyColumnIdxConfig);

    int numRanges;
    std::string kTMP_PERMUTATION = "SpMVtmpColumnPermuation"; 
    ComputeUtilities::RangeContraction(
        kTMP_COLUMNS, 
        targetPointer.rowRanges, 
        kTMP_PERMUTATION, 
        &numRanges, 
        Dispatcher()
    );

    ComputeUtilities::ensureBuffer<idmat3>(targetPointer.matrix, numHessianEntries, bm);

    DispatchConfig reorderHessianConfig(numHessianEntries);
    reorderHessianConfig.Buffer(MATRIX);
    reorderHessianConfig.Buffer(targetPointer.matrix);
    reorderHessianConfig.Buffer(kTMP_PERMUTATION);
    reorderHessianConfig.Uniform("numHessianEntries", (unsigned int)numHessianEntries);
    Dispatcher()->Dispatch("reorder_hessian.comp", reorderHessianConfig);


    endComputeDuration();

}


std::vector<dvec3> SparseMatrixVector::CpuMultiply(
    const std::vector<idmat3>& M,
    const std::vector<dvec3>& x
){
    int numX = x.size();

    std::vector<dvec3> smv(numX, dvec3(0.0));
    std::vector<bool> writtenResult(numX, false);

    for (const auto& entry : M)
    {
        if (entry.r >= numX || entry.c >= numX)
        {
            LOG_ERROR()
                << "[CPU HasConverged] Matrix index out of bounds: ("
                << entry.r << ", " << entry.c << ")";

            return {};
        }

        dvec3 v = x[entry.c];
        dmat3 m = entry.m;

        smv[entry.r] += m * v;
        writtenResult[entry.r] = true;
    }

    for(const auto& written : writtenResult){
        if(!written){
            LOG_ERROR() << "Missing row from matrix";
            return {};
        }
    }

    return smv;
}


void SparseMatrixVector::Multiply(const SortedMatrixPointer& sortedMatrix, const std::string& VECTOR, double* elapsed)
{
    startComputeDuration();


    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numVec = bm->NumElements(VECTOR);
    int numRows = bm->NumElements(sortedMatrix.rowRanges);


    ComputeUtilities::ensureBuffer<dvec3>(GetHVP(), numVec, bm);
    ComputeUtilities::ZeroDvec3(Dispatcher(), GetHVP());
    
    if (numRows <= 0)
    {
        return;
    }

    int threadsPerRow = 64;

    DispatchConfig hvpConfig(numRows * threadsPerRow);

    hvpConfig.Buffer(sortedMatrix.matrix);
    hvpConfig.Buffer(sortedMatrix.rowRanges);
    hvpConfig.Buffer(VECTOR);
    hvpConfig.Buffer(GetHVP());

    hvpConfig.Uniform("numVec", static_cast<unsigned int>(numVec));
    hvpConfig.Uniform("numRows", static_cast<unsigned int>(numRows));
    hvpConfig.Uniform("threadsPerRow", static_cast<unsigned int>(threadsPerRow));

    Dispatcher()->Dispatch("sparse_hvp.comp", hvpConfig, elapsed);

    endComputeDuration();
}

void SparseMatrixVector::FusedCgSpMV(const SortedMatrixPointer& sortedMatrix, const std::string& P, const std::string& R, double beta, const std::string& DOT_RESULT, double* elapsed)
{
    startComputeDuration();


    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numVec = bm->NumElements(P);
    int numRows = bm->NumElements(sortedMatrix.rowRanges);
   
    ComputeUtilities::ensureBuffer<dvec3>(GetHVP(), numVec, bm);
    ComputeUtilities::ensureBuffer<double>(DOT_RESULT, numVec, bm);
    
    if (numRows <= 0)
    {
        return;
    }

    int threadsPerRow = 64;


    DispatchConfig cgHvpConfig(numRows * threadsPerRow);
    cgHvpConfig.Buffer(sortedMatrix.matrix);
    cgHvpConfig.Buffer(sortedMatrix.rowRanges);
    cgHvpConfig.Buffer(P);
    cgHvpConfig.Buffer(R);
    cgHvpConfig.Buffer(GetHVP());
    cgHvpConfig.Buffer(DOT_RESULT);
    cgHvpConfig.Uniform("numRows", (unsigned int)numRows);
    cgHvpConfig.Uniform("threadsPerRow", (unsigned int)threadsPerRow);
    cgHvpConfig.Uniform("beta", (double)beta);

    Dispatcher()->Dispatch("cg_fused_spmv.comp", cgHvpConfig, elapsed);

    endComputeDuration();
}