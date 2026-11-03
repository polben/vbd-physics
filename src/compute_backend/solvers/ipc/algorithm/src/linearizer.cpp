#include "linearizer.h"
#include "base_algorithm.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "logging.h"
#include "sparse_matrix_vector.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include "ipc_solver.h"

ConjugateGradientMinimizer::ConjugateGradientMinimizer(IpcSolver* solver) : BaseAlgorithm(solver){
    this->sparseMatrixVectorOperator = std::make_unique<SparseMatrixVector>(solver);

}

SolutionStatus ConjugateGradientMinimizer::SolveFused(const std::string& Ma, const std::string& B, double tolerance, unsigned int maxIterations, unsigned int* totalIterations){

    startComputeDuration();

    const int kRecuceElements = 4;

    SortedMatrixPointer fusedCgMatrixPointer("cgSortedMatrix");
    sparseMatrixVectorOperator->SortMatrix(Ma, fusedCgMatrixPointer);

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
        sparseMatrixVectorOperator->FusedCgSpMV(
            fusedCgMatrixPointer, 
            P,
            R,
            beta, 
            DOT_BUFFER, 
            nullptr);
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
            break;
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

    SortedMatrixPointer ogCgMatrixPointer("originalCGsortedMatrixPointer");
    sparseMatrixVectorOperator->SortMatrix(Ma, ogCgMatrixPointer);

    unsigned int iteration = 0;
    while(iteration < maxIterations){

        sparseMatrixVectorOperator->Multiply(ogCgMatrixPointer, P, nullptr);
        const std::string& MaP = sparseMatrixVectorOperator->GetHVP();

        double pMaP = ComputeUtilities::DotDvec3(
            Dispatcher(), numElements, P, MaP);

        if(pMaP <= 0.0 && iteration == 0)
        {
            LOG_ERROR() << "[ConjugateMinimizer::Solve] Non-SPD Hessian on first iteration";
            return SolutionStatus::FAILURE;
        }

        if(pMaP <= 0.0){
            LOG_WARN_THROTTLE(1) << "[ConjugateMinimizer::Solve] Encountered a Non-SPD hessian it=" << iteration;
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
    SortedMatrixPointer preconditioner,
    std::string RHS,
    double tolerance,
    unsigned int maxIterations,
    unsigned int* totalIterations)
{
    startComputeDuration();

    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numElements = bm->NumElements(RHS);
    int numPreconditioners = bm->NumElements(preconditioner.matrix);

    if (numPreconditioners < numElements) {
        LOG_ERROR() << "[ConjugateGradientMinimizer::SolvePCG] Preconditioner has to be at least diagonal";
        endComputeDuration();
        return SolutionStatus::FAILURE;
    }

    ComputeUtilities::ensureBuffer<dvec3>(P, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(R, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(Z, numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(DX, numElements, bm);

    Precondition(RHS, preconditioner, Z);

    ComputeUtilities::CopyDvec3(Z, P, Dispatcher());
    
    DispatchConfig initPcgConfig(numElements);
    initPcgConfig.Buffer(RHS);
    initPcgConfig.Buffer(DX);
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

    SortedMatrixPointer pcgSortedMatrixPointer("pcgSortedMatrixPtr");
    sparseMatrixVectorOperator->SortMatrix(COMPACT_HESSIANS, pcgSortedMatrixPointer);

    unsigned int iteration = 0;

    while (iteration < maxIterations) {

        sparseMatrixVectorOperator->Multiply(pcgSortedMatrixPointer, P, nullptr);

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
        if (!Precondition(R, preconditioner, Z)) {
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

SolutionStatus ConjugateGradientMinimizer::SolveJPCG(
    std::string M,
    std::string INV_DIAG,
    std::string LU,
    std::string RHS,
    double tolerance,
    unsigned int maxIterations,
    unsigned int* totalIterations)
{
    startComputeDuration();

    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numElements = bm->NumElements(RHS);
    int numPreconditioners = bm->NumElements(INV_DIAG);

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
    initPcgConfig.Buffer(INV_DIAG);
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

    SortedMatrixPointer pcgSortedMatrixPointer("pcgSortedMatrixPtr");
    sparseMatrixVectorOperator->SortMatrix(M, pcgSortedMatrixPointer);

    unsigned int iteration = 0;

    SortedMatrixPointer jpcgInvDiag("jpcgInvDiag");
    SortedMatrixPointer jpcgLu("jpcgLu");
    sparseMatrixVectorOperator->SortMatrix(INV_DIAG, jpcgInvDiag);
    sparseMatrixVectorOperator->SortMatrix(LU, jpcgLu);

    while (iteration < maxIterations) {

        sparseMatrixVectorOperator->Multiply(pcgSortedMatrixPointer, P, nullptr);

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

        // Initialize the Jacobi guess to zero.
        ComputeUtilities::ZeroDvec3(Dispatcher(), Z);

        // Perform one Jacobi iteration.
        for(int i = 0; i < 1; i++){
            JacobiIteration(Z, R, jpcgInvDiag, jpcgLu);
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


bool ConjugateGradientMinimizer::Precondition(std::string DIR, SortedMatrixPointer preconditioner, std::string TRANSFORMED_DIR){
    int numelements = BufferManager()->NumElements(DIR);
    int numinv = BufferManager()->NumElements(preconditioner.matrix);

    if(numinv < numelements){
        LOG_ERROR() << "Precondition invalid matrix";
        return false;
    }


    sparseMatrixVectorOperator->Multiply(preconditioner, DIR);

    ComputeUtilities::ensureBuffer<dvec3>(TRANSFORMED_DIR, numelements, BufferManager());
    ComputeUtilities::CopyDvec3(sparseMatrixVectorOperator->GetHVP(), TRANSFORMED_DIR, Dispatcher());    

    return true;
}

bool ConjugateGradientMinimizer::PreconditionJacobi(std::string RESIDUAL, std::string INV_DIAGONAL, std::string LU){
    // iterate m times:
    // z+1 = z + invdiag * (residual - COMPACT_H * z);

    // return z + m


    return true;
}

SolutionStatus ConjugateGradientMinimizer::SolveJacobi(
    std::string M,
    std::string INV_DIAG,
    std::string LU,
    std::string RHS,
    double tolerance,
    unsigned int maxIterations,
    unsigned int* totalIterations,
    bool verbose
) {
    const int numElements = BufferManager()->NumElements(RHS);

    SortedMatrixPointer sortedDiag("solveJacobiSortedInvdiag");
    SortedMatrixPointer sortedLU("solveJacobiSortedLU");
    SortedMatrixPointer sortedM("solveJacobiSortedM");

    sparseMatrixVectorOperator->SortMatrix(M, sortedM);
    sparseMatrixVectorOperator->SortMatrix(INV_DIAG, sortedDiag);
    sparseMatrixVectorOperator->SortMatrix(LU, sortedLU);


    ComputeUtilities::ensureBuffer<dvec3>(
        DX, numElements, BufferManager()
    );

    ComputeUtilities::ZeroDvec3(Dispatcher(), DX);
    

    unsigned int iteration = 0;
    bool converged = false;

    std::vector<double> norms;

    bool error = false;

    int maxDiverge = 5;

    while (iteration < maxIterations) {

        JacobiIteration(DX, RHS, sortedDiag, sortedLU);


        
        double norm;
        if (HasConverged(sortedM, DX, RHS, tolerance, &norm) && iteration % 10 == 0) {
            converged = true;
            break;
        }

        ++iteration;



        norms.push_back(norm);

        if(norms.size() >= maxDiverge){
            bool diverges = true;

            for(int i = 0; i < maxDiverge - 1; i++){
                if(norms[iteration - maxDiverge + i] > norms[iteration - maxDiverge + i + 1]){
                    diverges = false;
                    break;
                }
            }

            if(diverges){
                LOG_ERROR() << "Jacobi iteration diverging";
                error = true;
                break;
            }
        }

        if(verbose){
            LOG_INFO() << "Jacobi iteration " << iteration << " inf-norm " << norm;
        }


        if(!std::isfinite(norm)){
            error = true;
            break;
        }

    }

    if(error){
        for(const auto& norm : norms){
            LOG_ERROR() << "iteration norm= " << norm;
        }
    }    

    if (totalIterations != nullptr) {
        *totalIterations = iteration;
    }

    if (!converged) {
        LOG_ERROR() << "Jacobi did not converge within "
                    << maxIterations << " iterations";

        return SolutionStatus::FAILURE;
    }

    return SolutionStatus::VALID;
}


void ConjugateGradientMinimizer::JacobiIteration(std::string CURRENT_GUESS, std::string RHS, const SortedMatrixPointer& sortedInvDiag, const SortedMatrixPointer& sortedLU){
    
    int numElements = BufferManager()->NumElements(RHS);
    int numElementsX = BufferManager()->NumElements(CURRENT_GUESS);
    int numDiagonals = BufferManager()->NumElements(sortedInvDiag.matrix);


    if(numElements != numElementsX || numDiagonals != numElements){
        LOG_ERROR() << "[ConjugateGradientMinimizer::JacobiIteration] invalid parameters";
        return;
    }

    sparseMatrixVectorOperator->Multiply(sortedLU, CURRENT_GUESS);


    DispatchConfig jacobiIterationConfig(numElements);
    jacobiIterationConfig.Buffer(CURRENT_GUESS);
    jacobiIterationConfig.Buffer(sparseMatrixVectorOperator->GetHVP());
    jacobiIterationConfig.Buffer(RHS);
    jacobiIterationConfig.Buffer(sortedInvDiag.matrix);
    jacobiIterationConfig.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("jacobi_iterate.comp", jacobiIterationConfig);

}

bool ConjugateGradientMinimizer::HasConverged(
    const SortedMatrixPointer& A, 
    const std::string& CURRENT_GUESS, 
    const std::string& RHS, 
    double tolerance, 
    double* infNormOut,
    std::vector<dvec3>* outSpMV
){

    int numElementsRhs = BufferManager()->NumElements(RHS);
    int numElementsGuess = BufferManager()->NumElements(CURRENT_GUESS);

    if(numElementsRhs <= 0){
        LOG_ERROR() << "RHS has no elements";
        if(infNormOut != nullptr){
            *infNormOut = std::numeric_limits<double>::max();
        }
        return false;
    }

    if(numElementsRhs != numElementsGuess){
        LOG_ERROR() << "CURRENT_GUESS and RHS dont match";
        if(infNormOut != nullptr){
            *infNormOut = std::numeric_limits<double>::max();
        }
        return false;
    }

    


    // note: bug: i cannot multiply this with the gpu for some reason
    bool cpuMultiply = false;
    std::vector<dvec3> sparseMultiplied;

    if(cpuMultiply){
        std::vector<idmat3> readbackM;
        BufferManager()->getData(A.matrix, readbackM);

        std::vector<dvec3> readbackCurrentGuess;
        BufferManager()->getData(CURRENT_GUESS, readbackCurrentGuess);

        std::vector<dvec3> readbackRhs;
        BufferManager()->getData(RHS, readbackRhs);

        sparseMultiplied = sparseMatrixVectorOperator->CpuMultiply(
            readbackM, readbackCurrentGuess);
        ComputeUtilities::ensureBuffer<dvec3>(sparseMatrixVectorOperator->GetHVP(), numElementsRhs, BufferManager());
        BufferManager()->setData(sparseMatrixVectorOperator->GetHVP(), sparseMultiplied);
    }else{
        //SortedMatrixPointer resortedA("resortedA");
        //sparseMatrixVectorOperator->SortMatrix(A.matrix, resortedA);

        //sparseMatrixVectorOperator->Multiply(resortedA, CURRENT_GUESS);
        sparseMatrixVectorOperator->Multiply(A, CURRENT_GUESS);
        BufferManager()->getData(sparseMatrixVectorOperator->GetHVP(), sparseMultiplied);
    }


    if(outSpMV != nullptr){
        *outSpMV = sparseMultiplied;
    }

    const std::string kDIFFERENCE = "convergenceTmpDifferenceBuffer";
    ComputeUtilities::ensureBuffer<dvec3>(kDIFFERENCE, numElementsGuess, BufferManager());


    DispatchConfig differenceConfig(numElementsRhs);
    differenceConfig.Buffer(sparseMatrixVectorOperator->GetHVP());
    differenceConfig.Buffer(RHS);
    differenceConfig.Buffer(kDIFFERENCE);
    differenceConfig.Uniform("numElements", (unsigned int)numElementsRhs);
    Dispatcher()->Dispatch("linearizer_difference.comp", differenceConfig);


    int numDiffs = BufferManager()->NumElements(kDIFFERENCE);

    if(numDiffs != numElementsRhs){
        LOG_ERROR() << "has converged invalid buffers";
        return false;
    }
    double currentInfNorm = ComputeUtilities::MaxLengthDvec3(Dispatcher(), numDiffs, kDIFFERENCE);


    if(infNormOut != nullptr){
        *infNormOut = currentInfNorm;
    }

    return currentInfNorm <= tolerance;
}


