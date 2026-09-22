#include "sparse_matrix_vector.h"
#include "base_algorithm.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"


SparseMatrixVector::SparseMatrixVector(ComputeDispatcher*  dispatcher) : BaseAlgorithm(dispatcher){
}

void SparseMatrixVector::Multiply(const std::string& MATRIX, const std::string& VECTOR){
    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int lenV = bm->NumElements(VECTOR);

    ComputeUtilities::ensureBuffer<dvec3>(GetHVP(), lenV, bm);
    ComputeUtilities::ensureBuffer<unsigned int>(LOCKS, lenV, bm);
    
    ComputeUtilities::ZeroUint(Dispatcher(), LOCKS);
    ComputeUtilities::ZeroDvec3(Dispatcher(), GetHVP());

    int numElements = bm->NumElements(MATRIX);

    DispatchConfig hvpConfig(numElements);
    hvpConfig.Buffer(MATRIX);
    hvpConfig.Buffer(VECTOR);
    hvpConfig.Buffer(GetHVP());
    hvpConfig.Buffer(LOCKS);
    hvpConfig.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("sparse_hvp.comp", hvpConfig);


}
