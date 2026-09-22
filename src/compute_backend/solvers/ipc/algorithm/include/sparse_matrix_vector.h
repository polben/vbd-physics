#pragma once


#include "base_algorithm.h"
#include "compute_dispatcher.h"



class SparseMatrixVector : public BaseAlgorithm {
public:
    SparseMatrixVector(ComputeDispatcher* dispatcher);

    
    // Matrix is array of idmat3
    // vector is dvec3
    void Multiply(const std::string& MATRIX, const std::string& VECTOR);

    const std::string& GetHVP(){ return HVP; }
    
private:
    std::string HVP = "hvpSparseMatrixVector";
    std::string LOCKS = "hvpSparseMatrixVectorLocks";
};