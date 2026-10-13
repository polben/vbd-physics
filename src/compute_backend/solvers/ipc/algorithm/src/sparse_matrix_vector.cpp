#include "sparse_matrix_vector.h"
#include "base_algorithm.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"


SparseMatrixVector::SparseMatrixVector(ComputeDispatcher*  dispatcher) : BaseAlgorithm(dispatcher){
}

void SparseMatrixVector::SortMatrix(const std::string& MATRIX){
    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();
    
    int numHessianEntries = bm->NumElements(MATRIX);

    // copy row indices
    ComputeUtilities::ensureBuffer<unsigned int>(GetSortedRowIndices(), numHessianEntries, bm);

    DispatchConfig copyColumnIdxConfig(numHessianEntries);
    copyColumnIdxConfig.Buffer(MATRIX);
    copyColumnIdxConfig.Buffer(GetSortedRowIndices());
    copyColumnIdxConfig.Uniform("numHessianEntries", (unsigned int)numHessianEntries);
    Dispatcher()->Dispatch("copy_hvp_row.comp", copyColumnIdxConfig);

    // sort hessians by row index
    // 0,0,0,2,3,9,9,9...
    ComputeUtilities::ensureBuffer<unsigned int>(GetSortingRowIncices(), numHessianEntries, bm);
    ComputeUtilities::IndexBuffer(GetSortingRowIncices(), Dispatcher());
    
    ComputeUtilities::Radix(GetSortedRowIndices(), GetSortingRowIncices(), Dispatcher(), numHessianEntries);

    ComputeUtilities::ensureBuffer<idmat3>(REORDERED_HESSIAN, numHessianEntries, bm);

    DispatchConfig reorderHessianConfig(numHessianEntries);
    reorderHessianConfig.Buffer(MATRIX);
    reorderHessianConfig.Buffer(REORDERED_HESSIAN);
    reorderHessianConfig.Buffer(GetSortingRowIncices());
    reorderHessianConfig.Uniform("numHessianEntries", (unsigned int)numHessianEntries);
    Dispatcher()->Dispatch("reorder_hessian.comp", reorderHessianConfig);

    CompactRanges();
}

void SparseMatrixVector::CompactRanges(){
    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();
    
    int numHessianEntries = bm->NumElements(GetReorderedHessian());

    // determine range flags
    // 1,0,0,1,1,1,0,0...
    ComputeUtilities::ensureBuffer<unsigned int>(GetRangeFlags(), numHessianEntries, bm);

    DispatchConfig rangeFlagConfig(numHessianEntries);
    rangeFlagConfig.Buffer(GetSortedRowIndices());
    rangeFlagConfig.Buffer(GetRangeFlags());
    rangeFlagConfig.Uniform("numElements", (unsigned int)numHessianEntries);
    Dispatcher()->Dispatch("row_range_flags.comp", rangeFlagConfig);

    // prefix range flags
    // 0,0,0,1,2,3,3,3....
    ComputeUtilities::ensureBuffer<unsigned int>(GetRangeFlagPrefixes(), numHessianEntries, bm);

    ComputeUtilities::PrefixScan(GetRangeFlags(), GetRangeFlagPrefixes(), numHessianEntries, 1, Dispatcher());

    int numRows = 0;

    if (numHessianEntries > 0)
    {
        unsigned int lastPrefix = ComputeUtilities::ReadValueAt<unsigned int>(
            numHessianEntries - 1,
            GetRangeFlagPrefixes(),
            bm
        );

        unsigned int lastFlag = ComputeUtilities::ReadValueAt<unsigned int>(
            numHessianEntries - 1,
            GetRangeFlags(),
            bm
        );

        numRows = static_cast<int>(lastPrefix + lastFlag);
    }

    if(numRows <= 0){
        std::cerr << "0 rows calculated in hvp" << std::endl;
        return;
    }

    // scatter row starts
    std::string ROW_STARTS = "hvpRowStartBuffer";

    ComputeUtilities::ensureBuffer<unsigned int>(ROW_STARTS, numRows, bm);

    DispatchConfig scatterRowStartsConfig(numHessianEntries);
    scatterRowStartsConfig.Buffer(GetRangeFlags());
    scatterRowStartsConfig.Buffer(GetRangeFlagPrefixes());
    scatterRowStartsConfig.Buffer(ROW_STARTS);
    scatterRowStartsConfig.Uniform("numHessianEntries", (unsigned int)numHessianEntries);
    Dispatcher()->Dispatch("scatter_row_start.comp", scatterRowStartsConfig);


    // construct row ranges
    // (0,0,3), (2,3,4), (3,4,5), (9,5,...), ... 
    ComputeUtilities::ensureBuffer<rowrange>(ROW_RANGES, numRows, bm);

    DispatchConfig constructRowRangeConfig(numRows);
    constructRowRangeConfig.Buffer(ROW_STARTS);
    constructRowRangeConfig.Buffer(GetSortedRowIndices()); // !!!
    constructRowRangeConfig.Buffer(ROW_RANGES);
    constructRowRangeConfig.Uniform("numRows", (unsigned int)numRows);
    constructRowRangeConfig.Uniform("numHessianEntries", (unsigned int)numHessianEntries);
    Dispatcher()->Dispatch("construct_row_ranges.comp", constructRowRangeConfig);

}

void SparseMatrixVector::Multiply(const std::string& VECTOR)
{
    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numVec = bm->NumElements(VECTOR);
    int numRows = bm->NumElements(GetRowRanges());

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
}