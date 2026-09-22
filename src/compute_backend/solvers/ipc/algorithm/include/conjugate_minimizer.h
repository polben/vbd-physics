#pragma once


#include "base_algorithm.h"
#include "compute_dispatcher.h"
#include "gradient_builder.h"
#include "hessian_builder.h"
#include "sparse_matrix_vector.h"
#include <memory>

class ConjugateMinimizer : public BaseAlgorithm{
public:
    ConjugateMinimizer(ComputeDispatcher* dispatcher);

    void Minimize(GradientBuilder* gradientBuilder, HessianBuilder* hessianBuilder);

private:
    std::unique_ptr<SparseMatrixVector> sparseMatrixVectorOperator;
};