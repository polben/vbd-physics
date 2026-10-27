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

ConjugateGradientMinimizer::ConjugateGradientMinimizer(IpcSolver* solver) : BaseAlgorithm(solver){
    this->sparseMatrixVectorOperator = std::make_unique<SparseMatrixVector>(solver);

}

SolutionStatus ConjugateGradientMinimizer::SolveFused(const std::string& Ma, const std::string& B, double tolerance, unsigned int maxIterations, unsigned int* totalIterations){

    startComputeDuration();

    const int kRecuceElements = 4;

    sparseMatrixVectorOperator->SortMatrix(Ma);

    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();
    int numElements = bm->NumElements(B);

    ComputeUtilities::ensureBuffer<dvec3>(P, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(R, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(DX, numElements, bm);
    ComputeUtilities::ensureBuffer<double>(DOT_BUFFER, numElements, bm);
    
    DispatchConfig initFusedCg(numElements);
    initFusedCg.Buffer(B);
    initFusedCg.Buffer(P);
    initFusedCg.Buffer(R);
    initFusedCg.Buffer(DX);
    initFusedCg.Buffer(DOT_BUFFER);
    initFusedCg.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("init_fused_cg.comp", initFusedCg);
    
    std::string reductionBuffer;
    bool success = ComputeUtilities::ReduceDoubles2(numElements, DOT_BUFFER,
        &reductionBuffer, Dispatcher(), kRecuceElements);

    double rho = ComputeUtilities::ReadValueAt<double>(0, reductionBuffer, BufferManager());
    double rho0 = rho;
    double alpha = 1.0;
    double beta = 0.0;
    
    if (!std::isfinite(rho) || rho < 0.0)
    {
        LOG_ERROR() << "[ConjugateGradientMinimizer::SolveFused] rho is infinite or negative";
        endComputeDuration();
        return SolutionStatus::FAILURE;
    }

    if (rho == 0.0)
    {
        if (totalIterations != nullptr)
        {
            *totalIterations = 0;
        }

        endComputeDuration();
        return SolutionStatus::VALID;
    }


    unsigned int iteration = 0;
    while(iteration < maxIterations){

        // calculate M*P dot P
        sparseMatrixVectorOperator->FusedCgSpMV(P, R, beta, DOT_BUFFER, nullptr);
        const std::string& MaP = sparseMatrixVectorOperator->GetHVP();

        ComputeUtilities::ReduceDoubles2(numElements, DOT_BUFFER,
            &reductionBuffer, Dispatcher(), kRecuceElements);
        
        double pMaP = ComputeUtilities::ReadValueAt<double>(0, reductionBuffer, BufferManager());


        if(pMaP <= 0.0 && iteration == 0)
        {
            LOG_ERROR() << "[ConjugateMinimizer::FusedSolve] Non-SPD Hessian on first iteration";
            endComputeDuration();
            return SolutionStatus::FAILURE;
        }

        if(pMaP <= 0.0){
            LOG_WARN_THROTTLE(2000) << "[ConjugateMinimizer::FusedSolve] Encountered a Non-SPD hessian";
            endComputeDuration();
            return SolutionStatus::PARTIAL;
        }

        double alpha = rho / pMaP;

        DispatchConfig alphaFusedConfig(numElements);
        alphaFusedConfig.Buffer(DX);
        alphaFusedConfig.Buffer(R);
        alphaFusedConfig.Buffer(P);
        alphaFusedConfig.Buffer(MaP);
        alphaFusedConfig.Buffer(DOT_BUFFER);
        alphaFusedConfig.Uniform("numElements", (unsigned int)numElements);
        alphaFusedConfig.Uniform("alpha", (double)alpha);
        alphaFusedConfig.Uniform("beta", (double)beta);
        Dispatcher()->Dispatch("cg_alpha_update_fused.comp", alphaFusedConfig);

        ComputeUtilities::ReduceDoubles2(numElements, DOT_BUFFER,
            &reductionBuffer, Dispatcher(), kRecuceElements);

        double rhoNew = ComputeUtilities::ReadValueAt<double>(0, reductionBuffer, BufferManager());

        iteration++;

        if(totalIterations != nullptr){
            *totalIterations = iteration;
        }

        // relative convergence
        if(sqrt(rhoNew) < tolerance * sqrt(rho0)){
            endComputeDuration();
            return SolutionStatus::VALID;
        }

        beta = rhoNew / rho;
        rho = rhoNew;

        
    }

    endComputeDuration();

    if(iteration == maxIterations){
        LOG_WARN() << "[ConjugateMinimizer::Solve] max_iterations reached=" << iteration;
        return SolutionStatus::PARTIAL;
    }

    return SolutionStatus::VALID;
}

SolutionStatus ConjugateGradientMinimizer::Solve(const std::string& Ma, const std::string& B, double tolerance, unsigned int maxIterations, unsigned int* totalIterations){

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

        // note: fuse with multiply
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

SolutionStatus ConjugateGradientMinimizer::SolvePCG(
    std::string COMPACT_HESSIANS,
    std::string INV_DIAGONAL,
    std::string RHS,
    double tolerance,
    unsigned int maxIterations,
    unsigned int* totalIterations)
{
    startComputeDuration();

    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numElements = bm->NumElements(RHS);
    int numPreconditioners = bm->NumElements(INV_DIAGONAL);

    if (numPreconditioners != numElements) {
        LOG_ERROR() << "[ConjugateGradientMinimizer::SolvePCG] Inverse diagonal must match number if gradients on rhs";
        endComputeDuration();
        return SolutionStatus::FAILURE;
    }

    ComputeUtilities::ensureBuffer<dvec3>(P, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(R, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(Z, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(DX, numElements, bm);

    DispatchConfig initPcgConfig(numElements);
    initPcgConfig.Buffer(RHS);
    initPcgConfig.Buffer(INV_DIAGONAL);
    initPcgConfig.Buffer(DX);
    initPcgConfig.Buffer(Z);
    initPcgConfig.Buffer(P);
    initPcgConfig.Buffer(R);
    initPcgConfig.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("pcg_init.comp", initPcgConfig);

    double rho = ComputeUtilities::DotDvec3(
        Dispatcher(), numElements, R, Z);

    double rho0 = rho;

    double residualNormSquared0 = ComputeUtilities::DotDvec3(
        Dispatcher(), numElements, R, R);

    if (residualNormSquared0 <= 0.0) {
        if (totalIterations != nullptr) {
            *totalIterations = 0;
        }

        endComputeDuration();
        return SolutionStatus::VALID;
    }

    if (!std::isfinite(rho) || rho <= 0.0) {
        LOG_ERROR() << "[ConjugateGradientMinimizer::SolvePCG] Invalid preconditioner or numerical breakdown";
        //endComputeDuration();
        //return SolutionStatus::FAILURE;
    }

    double initialResidualNorm = std::sqrt(residualNormSquared0);

    sparseMatrixVectorOperator->SortMatrix(COMPACT_HESSIANS);

    unsigned int iteration = 0;

    while (iteration < maxIterations) {

        sparseMatrixVectorOperator->Multiply(P);

        const std::string& HP = sparseMatrixVectorOperator->GetHVP();

        double pHp = ComputeUtilities::DotDvec3(
            Dispatcher(), numElements, P, HP);


        if(pHp <= 0.0 && iteration == 0)
        {
            LOG_ERROR() << "[ConjugateMinimizer::SolvePCG] Non-SPD Hessian on first iteration";
            endComputeDuration();
            return SolutionStatus::FAILURE;
        }

        if(pHp <= 0.0){
            LOG_WARN_THROTTLE(2000) << "[ConjugateMinimizer::SolvePCG] Encountered a Non-SPD hessian";
            endComputeDuration();
            return SolutionStatus::PARTIAL;
        }

        double alpha = rho / pHp;

        DispatchConfig alphaUpdateConfig(numElements);
        alphaUpdateConfig.Buffer(DX);
        alphaUpdateConfig.Buffer(R);
        alphaUpdateConfig.Buffer(P);
        alphaUpdateConfig.Buffer(HP);
        alphaUpdateConfig.Uniform("numElements", (unsigned int)numElements);
        alphaUpdateConfig.Uniform("alpha", alpha);

        Dispatcher()->Dispatch("cg_alpha_update.comp", alphaUpdateConfig);

        // Apply the preconditioner to the updated residual.
        if (!Precondition(R, INV_DIAGONAL, Z)) {
            endComputeDuration();
            LOG_ERROR() << "[ConjugateMinimizer::SolvePCG] Cannot precondition direction";
            return SolutionStatus::FAILURE;
        }

        double rhoNew = ComputeUtilities::DotDvec3(
            Dispatcher(), numElements, R, Z);

        // Relative convergence using the original residual.
        double residualNormSquared = ComputeUtilities::DotDvec3(
            Dispatcher(), numElements, R, R);

        if (std::sqrt(residualNormSquared) <
            tolerance * initialResidualNorm) {
            break;
        }

        if (!std::isfinite(rhoNew) || rhoNew <= 0.0) {
            LOG_ERROR() << "[ConjugateGradientMinimizer::SolvePCG] Nonpositive R^T * Z";
            endComputeDuration();
            return SolutionStatus::FAILURE;
        }

        double beta = rhoNew / rho;

        DispatchConfig betaUpdateConfig(numElements);
        betaUpdateConfig.Buffer(P);
        betaUpdateConfig.Buffer(Z);
        betaUpdateConfig.Uniform("beta", beta);
        betaUpdateConfig.Uniform("numElements", (unsigned int)numElements);

        Dispatcher()->Dispatch("cg_beta_update.comp", betaUpdateConfig);

        rho = rhoNew;

        iteration++;

        if (totalIterations != nullptr) {
            *totalIterations = iteration;
        }
    }

    endComputeDuration();

    if (iteration == maxIterations) {
        double residualNormSquared = ComputeUtilities::DotDvec3(
            Dispatcher(), numElements, R, R);

        if (std::sqrt(residualNormSquared) >
            tolerance * initialResidualNorm) {
            LOG_WARN()
                << "[ConjugateGradientMinimizer::SolvePCG] max_iterations reached=" << iteration;

            return SolutionStatus::PARTIAL;
        }
    }

    return SolutionStatus::VALID;
}


bool ConjugateGradientMinimizer::Precondition(std::string DIR, std::string INV_DIAGONAL, std::string TRANSFORMED_DIR){
    int numelements = BufferManager()->NumElements(DIR);
    int numinv = BufferManager()->NumElements(INV_DIAGONAL);

    if(numelements != numinv){
        LOG_ERROR() << "Inverse diagonal must match number if gradients on rhs";
        return false;
    }

    ComputeUtilities::ensureBuffer<dvec3>(TRANSFORMED_DIR, numelements, BufferManager());

    DispatchConfig preconditionConfig(numelements);
    preconditionConfig.Buffer(DIR);
    preconditionConfig.Buffer(INV_DIAGONAL);
    preconditionConfig.Buffer(TRANSFORMED_DIR);
    preconditionConfig.Uniform("numelements", (unsigned int)numelements);
    Dispatcher()->Dispatch("pcg_precondition.comp", preconditionConfig);

    return true;
}
