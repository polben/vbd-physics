#pragma once


#include "base_algorithm.h"
#include "hessian_module.h"
#include "sparse_matrix_vector.h"
#include <memory>



enum SolutionStatus{
    VALID = 0,
    FAILURE = 1,
    PARTIAL = 2,
};


class ConjugateGradientMinimizer : public BaseAlgorithm{
public:
    ConjugateGradientMinimizer(IpcSolver* solver);

    SolutionStatus Solve(const std::string& Ma, const std::string& B, 
        double tolerance = 1e-4, unsigned int maxIterations = 300, unsigned int* totalIterations = nullptr);
    SolutionStatus SolvePCG(std::string COMPACT_HESSIANS, std::string INV_DIAGONAL, std::string RHS, 
        double tolerance, unsigned int maxIterations, unsigned int* totalIterations);
    SolutionStatus SolveFused(const std::string& Ma, const std::string& B, 
        double tolerance = 1e-4, unsigned int maxIterations = 300, unsigned int* totalIterations = nullptr);
    bool Precondition(std::string DIR, std::string INV_DIAGONAL, std::string TRANSFORMED_DIR);
    
    const std::string& GetDX(){ return DX; }

    const SparseMatrixVector* GetSparseMVOperator(){
        return sparseMatrixVectorOperator.get();
    }



private:
    std::unique_ptr<SparseMatrixVector> sparseMatrixVectorOperator;

    std::string R = "conjugateMinimizerResidual";
    std::string P = "conjugateMinimizerDirection";
    std::string Z = "preconditionedConjugatePreconditioner";
    std::string DX = "conjugateMinimizerSolutionMinimizer";

    // fused operations
    std::string R_double = "cgResidual";
    std::string P_double = "cgDirection";
    std::string Z_double = "cgPreconditionedDirection";
    std::string DX_double = "cgSolutionMinimizer";
    std::string DOT_BUFFER = "cgDotProductBuffer";


};