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

void SparseMatrixVector::SortMatrix(const std::string& MATRIX){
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

    endComputeDuration();
}

void SparseMatrixVector::Multiply(const std::string& VECTOR)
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

    Dispatcher()->Dispatch("sparse_hvp.comp", hvpConfig);

    endComputeDuration();
}