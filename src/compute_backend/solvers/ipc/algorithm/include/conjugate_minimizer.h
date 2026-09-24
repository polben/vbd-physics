#pragma once


#include "base_algorithm.h"
#include "compute_dispatcher.h"
#include "gradient_builder.h"
#include "hessian_builder.h"
#include "sparse_matrix_vector.h"
#include <memory>



enum SolutionStatus{
    VALID = 0,
    FAILURE = 1,
    PARTIAL = 2,
};


class ConjugateMinimizer : public BaseAlgorithm{
public:
    ConjugateMinimizer(ComputeDispatcher* dispatcher);

    SolutionStatus Solve(const std::string& Ma, const std::string& B, double tolerance = 1e-4, unsigned int maxIterations = 300, unsigned int* totalIterations = nullptr);

    const std::string& GetDX(){ return DX; }
private:
    std::unique_ptr<SparseMatrixVector> sparseMatrixVectorOperator;

    std::string R = "conjugateMinimizerResidual";
    std::string P = "conjugateMinimizerDirection";

    std::string DX = "conjugateMinimizerSolutionMinimizer";

};