#pragma once


#include "base_algorithm.h"
#include "compute_dispatcher.h"

struct rowrange{
    unsigned int row;
    unsigned int begin;
    unsigned int end;
};

class SparseMatrixVector : public BaseAlgorithm {
public:
    SparseMatrixVector(ComputeDispatcher* dispatcher);

    
    // Matrix is array of idmat3
    // vector is dvec3
    void Multiply(const std::string& VECTOR);
    void SortMatrix(const std::string& MATRIX);
    void CompactRanges();

    const std::string& GetHVP(){ return HVP; }
    const std::string& GetReorderedHessian(){ return REORDERED_HESSIAN; }
    const std::string& GetRowRanges(){ return ROW_RANGES; }
    std::string& GetSortedRowIndices() { return SORTED_ROW_INDICES; }
    std::string& GetSortingRowIncices(){ return SORTING_INDICES; }
    std::string& GetRangeFlags(){ return RANGE_FLAGS; }
    std::string& GetRangeFlagPrefixes(){ return RANGE_FLAG_PREFIXES; }

private:
    void foo(){};
private:
    std::string HVP = "hvpSparseMatrixVector";

    std::string REORDERED_HESSIAN = "hvpReorderedHessian";
    std::string ROW_RANGES = "hvpReorderedRowRanges";

    std::string SORTED_ROW_INDICES = "hvpRowSortedIncices";
    std::string SORTING_INDICES = "hvpRowSortingIncices";

    std::string RANGE_FLAGS = "hvpRowRangeFlags";
    std::string RANGE_FLAG_PREFIXES = "hvpRowRangeFlagPrefixes";
};