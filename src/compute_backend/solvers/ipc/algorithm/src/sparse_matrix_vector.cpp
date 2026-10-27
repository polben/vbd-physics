#include "sparse_matrix_vector.h"
#include "base_algorithm.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "logging.h"
#include <limits>
#include <vector>


SparseMatrixVector::SparseMatrixVector(IpcSolver* solver) : BaseAlgorithm(solver){
}

void SparseMatrixVector::SortMatrix(const std::string& MATRIX, bool flatten){
    startComputeDuration();


    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();
    
    int numHessianEntries = bm->NumElements(MATRIX);

    // copy row indices
    ComputeUtilities::ensureBuffer<unsigned int>(GetSortedRowIndices(), numHessianEntries, bm);

    DispatchConfig copyColumnIdxConfig(numHessianEntries);
    copyColumnIdxConfig.Buffer(MATRIX);
    copyColumnIdxConfig.Buffer(GetSortedRowIndices());
    copyColumnIdxConfig.Uniform("numHessianEntries", (unsigned int)numHessianEntries);
    Dispatcher()->Dispatch("copy_hvp_row.comp", copyColumnIdxConfig);

    int numRanges;

    ComputeUtilities::RangeContraction(SORTED_ROW_INDICES, &ROW_RANGES, &numRanges, Dispatcher(),
        &SORTING_INDICES);

    ComputeUtilities::ensureBuffer<idmat3>(REORDERED_HESSIAN, numHessianEntries, bm);

    DispatchConfig reorderHessianConfig(numHessianEntries);
    reorderHessianConfig.Buffer(MATRIX);
    reorderHessianConfig.Buffer(REORDERED_HESSIAN);
    reorderHessianConfig.Buffer(GetSortingRowIncices());
    reorderHessianConfig.Uniform("numHessianEntries", (unsigned int)numHessianEntries);
    Dispatcher()->Dispatch("reorder_hessian.comp", reorderHessianConfig);

    if(flatten){
        FlattenMatrix(REORDERED_HESSIAN);
    }

    endComputeDuration();
}

void SparseMatrixVector::FlattenMatrix(const std::string& MATRIX){
    startComputeDuration();

    int numhessians = BufferManager()->NumElements(MATRIX);

    ComputeUtilities::ensureBuffer<double>(
        kFLAT_HESSIAN, numhessians * 9, BufferManager());
    ComputeUtilities::ensureBuffer<unsigned int>(
        kFLAT_HESSIAN_COLUMNS, numhessians, BufferManager());

    DispatchConfig flattenHessianConfig(numhessians);
    flattenHessianConfig.Buffer(MATRIX);
    flattenHessianConfig.Buffer(kFLAT_HESSIAN);
    flattenHessianConfig.Buffer(kFLAT_HESSIAN_COLUMNS);
    flattenHessianConfig.Uniform("numhessians", (unsigned int)numhessians);
    Dispatcher()->Dispatch("hessian_flatten.comp", flattenHessianConfig);
    
    endComputeDuration();
}


void SparseMatrixVector::MultiplyTiled(const std::string& VECTOR, double* elapsed)
{
    startComputeDuration();

    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numVec = bm->NumElements(VECTOR);
    int numRows = bm->NumElements(GetRowRanges());

    if (numRows <= 0)
    {
        endComputeDuration();
        return;
    }

    int groupSize = 64;
    int rowsPerGroup = 1;

    int groupsNeeded = (numRows + rowsPerGroup - 1) / rowsPerGroup;
    int threadsNeeded = groupsNeeded * groupSize;

    ComputeUtilities::ensureBuffer<dvec3>(GetHVP(), numVec, bm);
    ComputeUtilities::ZeroDvec3(Dispatcher(), GetHVP());

    DispatchConfig hvpConfig(threadsNeeded);

    hvpConfig.Buffer(GetReorderedHessian());
    hvpConfig.Buffer(GetRowRanges());
    hvpConfig.Buffer(VECTOR);
    hvpConfig.Buffer(GetHVP());

    hvpConfig.Uniform("numVec", static_cast<unsigned int>(numVec));
    hvpConfig.Uniform("numRows", static_cast<unsigned int>(numRows));
    hvpConfig.Uniform("rowsPerGroup", static_cast<unsigned int>(rowsPerGroup));

    Dispatcher()->Dispatch("sparse_hvp_tiled.comp", hvpConfig, elapsed);

    endComputeDuration();
}


void SparseMatrixVector::Multiply(const std::string& VECTOR, double* elapsed)
{
    startComputeDuration();


    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numVec = bm->NumElements(VECTOR);
    int numRows = bm->NumElements(GetRowRanges());


    bool printMatStats = false;
    if(printMatStats){
        std::vector<range> ranges;
        bm->getData(GetRowRanges(), ranges);

        unsigned int maxRangeLen = std::numeric_limits<unsigned int>::min();
        unsigned int minRangeLen = std::numeric_limits<unsigned int>::max();

        for(const auto& range : ranges){
            unsigned int rangeLen = range.end - range.start;

            minRangeLen = std::min(rangeLen, minRangeLen);
            maxRangeLen = std::max(rangeLen, maxRangeLen);
        }

        LOG_DEBUG_THROTTLE(1000) << "[SparseMatrixVector::Multiply] numRows=" << numRows;
        LOG_DEBUG_THROTTLE(1000) << "[SparseMatrixVector::Multiply] minRowElementCount=" << minRangeLen;
        LOG_DEBUG_THROTTLE(1000) << "[SparseMatrixVector::Multiply] maxRowElementCount=" << maxRangeLen;
    }

    ComputeUtilities::ensureBuffer<dvec3>(GetHVP(), numVec, bm);
    ComputeUtilities::ZeroDvec3(Dispatcher(), GetHVP());
    
    if (numRows <= 0)
    {
        return;
    }

    int threadsPerRow = 64;

    DispatchConfig hvpConfig(numRows * threadsPerRow);

    hvpConfig.Buffer(GetReorderedHessian());
    hvpConfig.Buffer(GetRowRanges());
    hvpConfig.Buffer(VECTOR);
    hvpConfig.Buffer(GetHVP());

    hvpConfig.Uniform("numVec", static_cast<unsigned int>(numVec));
    hvpConfig.Uniform("numRows", static_cast<unsigned int>(numRows));
    hvpConfig.Uniform("threadsPerRow", static_cast<unsigned int>(threadsPerRow));

    Dispatcher()->Dispatch("sparse_hvp.comp", hvpConfig, elapsed);

    endComputeDuration();
}

void SparseMatrixVector::FusedCgSpMV(const std::string& P, const std::string& R, double beta, const std::string& DOT_RESULT, double* elapsed)
{
    startComputeDuration();


    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numVec = bm->NumElements(P);
    int numRows = bm->NumElements(GetRowRanges());
   
    ComputeUtilities::ensureBuffer<dvec3>(GetHVP(), numVec, bm);
    ComputeUtilities::ensureBuffer<double>(DOT_RESULT, numVec, bm);
    
    if (numRows <= 0)
    {
        return;
    }

    int threadsPerRow = 64;


    DispatchConfig cgHvpConfig(numRows * threadsPerRow);
    cgHvpConfig.Buffer(GetReorderedHessian());
    cgHvpConfig.Buffer(GetRowRanges());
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