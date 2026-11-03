#pragma once


#include "base_algorithm.h"

struct rowrange{
    unsigned int row;
    unsigned int begin;
    unsigned int end;
};

struct SortedMatrixPointer{
public:
    SortedMatrixPointer(std::string matrixName){
        this->matrix = matrixName;
        this->rowRanges = matrixName + "_ranges";
        initialized = true;
    }
public:
    std::string matrix;
    std::string rowRanges;
    bool initialized = false;
};

class SparseMatrixVector : public BaseAlgorithm {
public:
    SparseMatrixVector(IpcSolver* solver);

    
    // Matrix is array of idmat3
    // vector is dvec3
    void Multiply(const SortedMatrixPointer& sortedMatrix, const std::string& VECTOR, double* elapsed = nullptr);
    void SortMatrix(const std::string& MATRIX, SortedMatrixPointer& targetPointer);
    void FusedCgSpMV(const SortedMatrixPointer& sortedMatrix, const std::string& P, const std::string& R, double beta, const std::string& DOT_RESULT, double* elapsed);
    std::vector<dvec3> CpuMultiply(
        const std::vector<idmat3>& M,
        const std::vector<dvec3>& x
    );
    const std::string& GetHVP(){ return HVP; }

private:
    void foo(){};
private:
    std::string HVP = "hvpSparseMatrixVector";





    int numProducedXD = 0;

};