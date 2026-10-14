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
#include <limits>
#include <memory>
#include <vector>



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


    std::cout << std::scientific << std::setprecision(17);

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
            // reaching a stationary-pointű
            currentStatus = SolverStatus::SUCCESS;
            break;
        }
      
        hessianBuilder->BuildHessians(stepSettings);

        // Hdx = -g
        const auto& solutionStatus = minimizer->Solve(hessianBuilder->GetH(), gradientBuilder->GetIpcGradient(),
            1e-8, 1000);

        if(solutionStatus == SolutionStatus::FAILURE){
            std::cerr << "[IpcSolver::Integrate] Conjugate Gradient failed, nit=" << solverIteration << std::endl;
            currentStatus = SolverStatus::ERROR;
            return;
        }

        if (solutionStatus == SolutionStatus::PARTIAL) {
            std::cerr << "[IpcSolver::Integrate] CG returned a partial solution" << std::endl;
        }

        double firstOrderEnergyGain = std::numeric_limits<double>::max();
        bool validDx = isDescent(gradientBuilder->GetIpcGradient(), minimizer->GetDX(), 
            &firstOrderEnergyGain);


        if(!validDx){
            std::cerr << "[IpcSolver::Integrate] [ERROR] Newton DX is not a descent direction" << std::endl;
            std::cerr << "[IpcSolver::Integrate] [DEBUG] current gradient (inf-norm)=" << gradientInfNorm << std::endl;

            double dxInfNorm = ComputeUtilities::MaxLengthDvec3(
                Dispatcher(), numElements, minimizer->GetDX());

            std::cerr << "[IpcSolver::Integrate] [DEBUG] proposed step dx (inf-norm)=" << dxInfNorm << std::endl;
            std::cerr << "[IpcSolver::Integrate] [DEBUG] first order Egain=" << firstOrderEnergyGain << std::endl;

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
                std::cerr << "[IpcSolver::LineSearch] [ERROR] Neither the newton nor the gradient direction can decrease energy" << std::endl;

                std::cerr << "[IpcSolver::Integrate] [ERROR] Newton line search failed to decrease energy" << std::endl;
                lineSearchResultNewton.PrintInfo();

                std::cerr << "[IpcSolver::Integrate] [ERROR] Gradient line search failed to decrease energy" << std::endl;
                lineSearchResultGradient.PrintInfo();

                currentStatus = SolverStatus::ERROR;
                break;
            }else{
                std::cerr << "[IpcSolver::LineSearch] [INFO] Gradient descent fallback performed" << std::endl;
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
            std::cout << "[IpcSolver::Integrate] [ERROR] maximum solver iterations reached" << std::endl;
        case SolverStatus::ERROR:
            {
                std::cerr << "[IpcSolver::Integrate] [ERROR] Solver status failure" << std::endl;
                std::cerr << "[IpcSolver::Integrate] [DEBUG] Solver energies:" << std::endl;


                for(int i = 0; i < iterationEnergyies.size(); i++){
                    std::cerr << "[IpcSolver::Integrate] [DEBUG] nit=" << i << ", E=" << iterationEnergyies[i] << std::endl;
                }

                for(int i = 0; i < gradientInfNorms.size(); i++){
                    std::cerr << "[IpcSolver::Integrate] [DEBUG] nit=" << i << ", G(inf-norm)=" << gradientInfNorms[i] << std::endl;
                }

                for(int i = 0; i < proposedStepInfNorms.size(); i++){
                    std::cerr << "[IpcSolver::Integrate] [DEBUG] nit=" << i << ", DX-newton(inf-norm)=" << proposedStepInfNorms[i] << std::endl;
                }

            }

            break;
    }

    std::cout << "[IpcSolver::/Integrate] nits=" << solverIteration << std::endl;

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
