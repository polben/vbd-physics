#include "conjugate_minimizer.h"
#include "base_algorithm.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "logging.h"
#include "sparse_matrix_vector.h"
#include <memory>
#include "ipc_solver.h"

ConjugateMinimizer::ConjugateMinimizer(IpcSolver* solver) : BaseAlgorithm(solver){
    this->sparseMatrixVectorOperator = std::make_unique<SparseMatrixVector>(solver);

}

SolutionStatus ConjugateMinimizer::Solve(const std::string& Ma, const std::string& B, double tolerance, unsigned int maxIterations, unsigned int* totalIterations){

    startComputeDuration();

    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numElements = bm->NumElements(B);

    // LOG_DEBUG_THROTTLE(1000) << "solving with " << bm->NumElements(Ma) << " hessians";

    ComputeUtilities::ensureBuffer<dvec3>(P, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(R, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(DX, numElements, bm);
    
    DispatchConfig initCG(numElements);
    initCG.Buffer(R);
    initCG.Buffer(P);
    initCG.Buffer(B);
    initCG.Buffer(DX); // = 0
    initCG.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("init_cg_minimizer.comp", initCG);

    double rho = ComputeUtilities::DotDvec3(
        Dispatcher(), numElements, R, R);
    double rho0 = rho;

    if (rho0 <= 0.0){
        std::cout << "cg immediately converged" << std::endl;
        if(totalIterations != nullptr){
            *totalIterations = 0;
        }
        return SolutionStatus::VALID;
    }

    sparseMatrixVectorOperator->SortMatrix(Ma);

    unsigned int iteration = 0;
    while(iteration < maxIterations){

        sparseMatrixVectorOperator->Multiply(P);
        const std::string& MaP = sparseMatrixVectorOperator->GetHVP();

        double pMaP = ComputeUtilities::DotDvec3(
            Dispatcher(), numElements, P, MaP);

        if(pMaP <= 0.0 && iteration == 0)
        {
            LOG_ERROR() << "[ConjugateMinimizer::Solve] Non-SPD Hessian on first iteration";
            return SolutionStatus::FAILURE;
        }

        if(pMaP <= 0.0){
            LOG_WARN_THROTTLE(2000) << "[ConjugateMinimizer::Solve] Encountered a Non-SPD hessian";
            return SolutionStatus::PARTIAL;
        }

        double alpha = rho / pMaP;

        DispatchConfig alphaUpdateConfig(numElements);
        alphaUpdateConfig.Buffer(DX);
        alphaUpdateConfig.Buffer(R);
        alphaUpdateConfig.Buffer(P);
        alphaUpdateConfig.Buffer(MaP);
        alphaUpdateConfig.Uniform("numElements", (unsigned int)numElements);
        alphaUpdateConfig.Uniform("alpha", (double)alpha);
        Dispatcher()->Dispatch("cg_alpha_update.comp", alphaUpdateConfig);

        double rhoNew = ComputeUtilities::DotDvec3(
            Dispatcher(), numElements, R, R);

        // relative convergence
        if(sqrt(rhoNew) < tolerance * sqrt(rho0)){
            break;
        }

        double beta = rhoNew / rho;

        DispatchConfig betaUpdateConfig(numElements);
        betaUpdateConfig.Buffer(P);
        betaUpdateConfig.Buffer(R);
        betaUpdateConfig.Uniform("beta", (double)beta);
        betaUpdateConfig.Uniform("numElements", (unsigned int)numElements);
        Dispatcher()->Dispatch("cg_beta_update.comp", betaUpdateConfig);

        rho = rhoNew;

        iteration++;
        if(totalIterations != nullptr){
            *totalIterations = iteration;
        }
    }

    endComputeDuration();

    if(iteration == maxIterations){
        LOG_WARN() << "[ConjugateMinimizer::Solve] max_iterations reached=" << iteration;
        return SolutionStatus::PARTIAL;
    }

    return SolutionStatus::VALID;

    
}
