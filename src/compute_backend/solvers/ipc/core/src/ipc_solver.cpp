#include "ipc_solver.h"
#include "activate_context.h"
#include "barzilai_borwein_minimizer.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "conjugate_minimizer.h"
#include "double_math.h"
#include "gradient_builder.h"
#include "gradient_descent_minimizer.h"
#include "line_search.h"
#include "potential_builder.h"
#include <iomanip>
#include <limits>
#include <memory>
#include <vector>
#include "logging.h"



IpcSolver::IpcSolver(OpenglContext* ctx) : SolverBase(ctx){

    ActivateContext act(ctx);

    this->ipcUtils = std::make_unique<IpcUtils>(this);
    this->potentialBuilder = std::make_unique<PotentialBuilder>(this);
    this->gradientBuilder = std::make_unique<GradientBuilder>(this);
    this->hessianBuilder = std::make_unique<HessianBuilder2>(this);
    
    this->minimizer = std::make_unique<ConjugateMinimizer>(Dispatcher());
    this->barzilaiBorweinMinimizer = std::make_unique<BarzilaiBorweinMinimizer>(Dispatcher());
    this->gradientMinimizer = std::make_unique<GradientDescentMinimizer>(Dispatcher());
    this->lineSearchModule = std::make_unique<LineSearch>(this);


    std::cout << std::fixed << std::setprecision(16);
    std::cerr << std::fixed << std::setprecision(16);


}

void IpcSolver::Integrate(SimulationSettings& stepSettings, GraphicsData* debugData){
   
    if(currentStatus != SolverStatus::SUCCESS){
        return;
    }

    int numElements = BufferManager()->NumElements(POSITION);

    if(numElements <= 0){
        return;
    }

    ipcUtils->InitTimestep(POSITION, INFO);


    int solverIteration = 0;

    std::vector<double> iterationEnergyies;
    std::vector<double> gradientInfNorms;
    std::vector<double> proposedStepInfNorms;

    while(solverIteration < kMaxSolverIterations){
        
        double Ecurrent = potentialBuilder->BuildPotentials(ipcUtils->GetX(), stepSettings);
        iterationEnergyies.push_back(Ecurrent);

        gradientBuilder->BuildGradients(stepSettings);

        double gradientInfNorm = ComputeUtilities::MaxLengthDvec3(
            Dispatcher(), numElements, gradientBuilder->GetIpcGradient());
        gradientInfNorms.push_back(gradientInfNorm);
        
        if(gradientInfNorm <= kProgressAccuracy){
            // reaching a stationary-point
            currentStatus = SolverStatus::SUCCESS;
            break;
        }
      
        hessianBuilder->BuildHessians(stepSettings);

        // Hdx = -g
        unsigned int cgIterations = 0;

        const auto& solutionStatus = minimizer->Solve(hessianBuilder->GetH(), gradientBuilder->GetIpcGradient(),
            1e-8, 1000, &cgIterations);

        if(cgIterations > maxCGs){
            maxCGs = cgIterations;
        }

        if(solutionStatus == SolutionStatus::FAILURE){
            LOG_ERROR() << "[IpcSolver::Integrate] Conjugate Gradient failed, nit=" << solverIteration;
            currentStatus = SolverStatus::ERROR;
            return;
        }

        if (solutionStatus == SolutionStatus::PARTIAL) {
            LOG_WARN() << "[IpcSolver::Integrate] CG returned a partial solution";
        }

        double firstOrderEnergyGain = std::numeric_limits<double>::max();
        bool validDx = isDescent(gradientBuilder->GetIpcGradient(), minimizer->GetDX(), 
            &firstOrderEnergyGain);


        if(!validDx){
            LOG_ERROR() << "[IpcSolver::Integrate] Newton DX is not a descent direction";
            LOG_DEBUG() << "[IpcSolver::Integrate] current gradient (inf-norm)=" << gradientInfNorm;

            double dxInfNorm = ComputeUtilities::MaxLengthDvec3(
                Dispatcher(), numElements, minimizer->GetDX());

            LOG_DEBUG() << "[IpcSolver::Integrate] proposed step dx (inf-norm)=" << dxInfNorm;
            LOG_DEBUG() << "[IpcSolver::Integrate] first order Egain=" << firstOrderEnergyGain;

            currentStatus = SolverStatus::ERROR;
            break;
        }

        // note: this helps with line search's numerical instability near a stationary point
        double dxInfNorm = ComputeUtilities::MaxLengthDvec3(Dispatcher(), numElements, minimizer->GetDX());
        proposedStepInfNorms.push_back(dxInfNorm);
        if(dxInfNorm <= kProgressAccuracy){
            currentStatus = SolverStatus::SUCCESS;
            break;
        }

        const auto& lineSearchResultNewton = lineSearchModule->Search(ipcUtils->GetX(), minimizer->GetDX(), gradientBuilder->GetIpcGradient(), 
            0.5, stepSettings, potentialBuilder.get(), kPerformLineSearch);

        if(!lineSearchResultNewton.GrabSuccess()){
            
            std::string NEGATIVE_GRADIENT = "ipcSolverNegativeGradient";

            ComputeUtilities::ensureBuffer<dvec3>(NEGATIVE_GRADIENT, numElements, BufferManager());
            ComputeUtilities::CopyDvec3(gradientBuilder->GetIpcGradient(), NEGATIVE_GRADIENT, Dispatcher());
            ComputeUtilities::MultiplyDvec3(NEGATIVE_GRADIENT, -1.0, Dispatcher());

            const auto& lineSearchResultGradient = lineSearchModule->Search(ipcUtils->GetX(), NEGATIVE_GRADIENT, gradientBuilder->GetIpcGradient(), 
            0.5, stepSettings, potentialBuilder.get(), kPerformLineSearch);

            if(!lineSearchResultGradient.GrabSuccess()){
                LOG_ERROR() << "[IpcSolver::LineSearch] Neither the newton nor the gradient direction can decrease energy";

                LOG_ERROR() << "[IpcSolver::Integrate] Newton line search failed to decrease energy";
                lineSearchResultNewton.PrintInfo();

                LOG_ERROR() << "[IpcSolver::Integrate] Gradient line search failed to decrease energy";
                lineSearchResultGradient.PrintInfo();

                currentStatus = SolverStatus::ERROR;
                break;
            }else{
                LOG_WARN() << "[IpcSolver::LineSearch] Gradient descent fallback performed";
            }

        }

        const auto& LINE_DX = lineSearchModule->GrabTrialDX();

        ComputeUtilities::AddDvec3(Dispatcher(), LINE_DX, ipcUtils->GetX());
        
        solverIteration++;
    }

    if(solverIteration >= kMaxSolverIterations){
        currentStatus = SolverStatus::INDEFINITE;
    }
    
    switch (currentStatus) {
        case SolverStatus::SUCCESS:
            ipcUtils->FinishTimestep(POSITION, ipcUtils->GetX(), VELOCITY, INFO, stepSettings);
            break;
        case SolverStatus::INDEFINITE:
            LOG_ERROR() << "[IpcSolver::Integrate] maximum solver iterations reached";
        case SolverStatus::ERROR:
            {
                LOG_ERROR() << "[IpcSolver::Integrate] Solver status failure";
                LOG_ERROR() << "[IpcSolver::Integrate] Solver energies:";


                for(int i = 0; i < iterationEnergyies.size(); i++){
                    LOG_ERROR() << "[IpcSolver::Integrate] nit=" << i << ", E=" << iterationEnergyies[i];
                }

                for(int i = 0; i < gradientInfNorms.size(); i++){
                    LOG_ERROR() << "[IpcSolver::Integrate] nit=" << i << ", G(inf-norm)=" << gradientInfNorms[i];
                }

                for(int i = 0; i < proposedStepInfNorms.size(); i++){
                    LOG_ERROR() << "[IpcSolver::Integrate] nit=" << i << ", DX-newton(inf-norm)=" << proposedStepInfNorms[i];
                }

            }

            break;
    }

    if(solverIteration > maxNits){
        maxNits = solverIteration;
    }
    
    if(currentStatus == SolverStatus::SUCCESS){
        LOG_INFO_THROTTLE(1000) << "[IpcSolver::/Integrate] current_nits=" << solverIteration
            << ", max_nits=" << maxNits << ", max_cg=" << maxCGs;
    }

    if(currentStatus != SolverStatus::SUCCESS){
        LOG_ERROR() << "[IpcSolver::Integrate] Halting solver, error occured, last nits=" << solverIteration;
    }

}

std::vector<dvec3> IpcSolver::GrabNodes() const {
    std::vector<dvec3> currentX;
    BufferManager()->getData(ipcUtils->GetX(), currentX);
    return currentX;
}

bool IpcSolver::isDescent(const std::string gradient, const std::string step, double* firstOrderGain){

    int numG = BufferManager()->NumElements(gradient);
    int numS = BufferManager()->NumElements(step);

    if(numG != numS){
        std::cerr << "[SystemEval] isDescent invalid parameters" << std::endl;
        return false;
    }

    double firstOrderDescent = ComputeUtilities::DotDvec3(Dispatcher(), numG, 
        gradient, step);

    if(firstOrderGain){
        *firstOrderGain = firstOrderDescent;
    }

    if(firstOrderDescent < 0){
        return true;
    }


    return false;
}
