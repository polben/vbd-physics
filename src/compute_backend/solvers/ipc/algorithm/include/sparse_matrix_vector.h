#pragma once


#include "base_algorithm.h"

struct rowrange{
    unsigned int row;
    unsigned int begin;
    unsigned int end;
};

class SparseMatrixVector : public BaseAlgorithm {
public:
    SparseMatrixVector(IpcSolver* solver);

    
    // Matrix is array of idmat3
    // vector is dvec3
    void Multiply(const std::string& VECTOR, double* elapsed = nullptr);
    void MultiplyTiled(const std::string& VECTOR, double* elapsed = nullptr);
    void SortMatrix(const std::string& MATRIX, bool flatten = false);
    void FlattenMatrix(const std::string& MATRIX);
    void FusedCgSpMV(const std::string& P, const std::string& R, double beta, const std::string& DOT_RESULT, double* elapsed);

    const std::string& GetHVP(){ return HVP; }
    const std::string& GetHVPDouble(){ return HVP_double; }
    const std::string& GetReorderedHessian(){ return REORDERED_HESSIAN; }
    const std::string& GetRowRanges(){ return ROW_RANGES; }
    const std::string& GetFlatHessian(){ return kFLAT_HESSIAN; }
    const std::string& GetFlatHessianColumns(){ return kFLAT_HESSIAN_COLUMNS; }
    std::string& GetSortedRowIndices() { return SORTED_ROW_INDICES; }
    std::string& GetSortingRowIncices(){ return SORTING_INDICES; }
    std::string& GetRangeFlags(){ return RANGE_FLAGS; }
    std::string& GetRangeFlagPrefixes(){ return RANGE_FLAG_PREFIXES; }

private:
    void foo(){};
private:
    std::string HVP = "hvpSparseMatrixVector";
    std::string HVP_double = "hvpFlatDoubleProduct";

    std::string REORDERED_HESSIAN = "hvpReorderedHessian";
    std::string ROW_RANGES = "hvpReorderedRowRanges";

    std::string SORTED_ROW_INDICES = "hvpRowSortedIncices";
    std::string SORTING_INDICES = "hvpRowSortingIncices";

    std::string RANGE_FLAGS = "hvpRowRangeFlags";
    std::string RANGE_FLAG_PREFIXES = "hvpRowRangeFlagPrefixes";

    const std::string kFLAT_HESSIAN = "hessianModuleFlatHessian";
    const std::string kFLAT_HESSIAN_COLUMNS = "hessianModuleFlatHessianColumns";


};