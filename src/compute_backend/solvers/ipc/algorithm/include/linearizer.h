#pragma once


#include "base_algorithm.h"
#include "hessian_module.h"
#include "sparse_matrix_vector.h"
#include <memory>
#include <vector>



enum SolutionStatus{
    VALID = 0,
    FAILURE = 1,
    PARTIAL = 2,
};

enum JacobiIterationResult{
    JSUCCESS,
    JERROR
};


class ConjugateGradientMinimizer : public BaseAlgorithm{
public:
    ConjugateGradientMinimizer(IpcSolver* solver);

    SolutionStatus Solve(const std::string& Ma, const std::string& B, 
        double tolerance = 1e-4, unsigned int maxIterations = 300, unsigned int* totalIterations = nullptr);
    SolutionStatus SolvePCG(std::string COMPACT_HESSIANS, SortedMatrixPointer preconditioner, std::string RHS, 
        double tolerance, unsigned int maxIterations, unsigned int* totalIterations);
    SolutionStatus SolveFused(const std::string& Ma, const std::string& B, 
        double tolerance = 1e-4, unsigned int maxIterations = 300, unsigned int* totalIterations = nullptr);
    SolutionStatus SolveJPCG(
        std::string M,
        std::string INV_DIAG,
        std::string LU,
        std::string RHS,
        double tolerance,
        unsigned int maxIterations,
        unsigned int* totalIterations = nullptr
    );
    SolutionStatus SolveJacobi(
        std::string M,
        std::string INV_DIAG,
        std::string LU,
        std::string RHS,
        double tolerance,
        unsigned int maxIterations,
        unsigned int* totalIterations = nullptr,
        bool verbose = false
    );

    bool Precondition(std::string DIR, SortedMatrixPointer preconditioner, std::string TRANSFORMED_DIR);
    bool PreconditionJacobi(std::string DIR, std::string INV_DIAGONAL, std::string TRANSFORMED_DIR);
    
    bool HasConverged(
        const SortedMatrixPointer& M, 
        const std::string& CURRENT_GUESS, 
        const std::string& RHS, 
        double tolerance = 1e-5, 
        double* infNormOut = nullptr,
        std::vector<dvec3>* outSpMV = nullptr
    );
    const std::string& GetDX(){ return DX; }

    void JacobiIteration(
        std::string JX, 
        std::string RHS, 
        const SortedMatrixPointer& sortedInvDiag, 
        const SortedMatrixPointer& sortedLU
    );

    SparseMatrixVector* GetSparseMVOperator(){
        return sparseMatrixVectorOperator.get();
    }



private:
    std::unique_ptr<SparseMatrixVector> sparseMatrixVectorOperator;

    std::string R = "conjugateMinimizerResidual";
    std::string P = "conjugateMinimizerDirection";
    std::string Z = "preconditionedConjugatePreconditioner";
    std::string DX = "conjugateMinimizerSolutionMinimizer";

    // fused operations
    std::string DOT_BUFFER = "cgDotProductBuffer";

};