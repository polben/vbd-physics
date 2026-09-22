#include "conjugate_minimizer.h"
#include "base_algorithm.h"
#include "compute_dispatcher.h"
#include "sparse_matrix_vector.h"
#include <memory>

ConjugateMinimizer::ConjugateMinimizer(ComputeDispatcher* dispatcher) : BaseAlgorithm(dispatcher){
    this->sparseMatrixVectorOperator = std::make_unique<SparseMatrixVector>(dispatcher);

}

void ConjugateMinimizer::Minimize(GradientBuilder* gradientBuilder, HessianBuilder* hessianBuilder){


    sparseMatrixVectorOperator->Multiply("hessians", "gradients");
}
