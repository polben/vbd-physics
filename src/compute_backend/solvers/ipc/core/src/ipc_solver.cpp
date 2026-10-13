#include "ipc_solver.h"
#include "activate_context.h"
#include "barzilai_borwein_minimizer.h"
#include "compute_utilities.h"
#include "conjugate_minimizer.h"
#include "double_math.h"
#include "gradient_builder.h"
#include "gradient_descent_minimizer.h"
#include "line_search.h"
#include "potential_builder.h"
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
   
    if(currentStatus == FAIL){
        return;
    }

    int numElements = BufferManager()->NumElements(POSITION);

    if(numElements <= 0){
        return;
    }

    ipcUtils->InitTimestep(POSITION, INFO);


    int solverIteration = 0;

    std::vector<double> iterationEnergyies;

    while(solverIteration < kMaxSolverIterations){
        

        gradientBuilder->BuildGradients(stepSettings);
        hessianBuilder->BuildHessians(stepSettings);

        double Ecurrent = potentialBuilder->BuildPotentials(ipcUtils->GetX(), stepSettings);
        iterationEnergyies.push_back(Ecurrent);

        // Hdx = -g
        const auto& solutionStatus = minimizer->Solve(hessianBuilder->GetH(), gradientBuilder->GetIpcGradient(),
            1e-4, 1000);

        if(solutionStatus == SolutionStatus::FAILURE){
            std::cerr << "[IpcSolver::Integrate] Conjugate Gradient failed, nit=" << solverIteration << std::endl;
            currentStatus = SolverStatus::FAIL;
            return;
        }

        if (solutionStatus == SolutionStatus::PARTIAL) {
            std::cerr << "[IpcSolver::Integrate] CG returned a partial solution" << std::endl;
        }


        std::string DX = minimizer->GetDX();
        
        double maxGradient = ComputeUtilities::MaxLengthDvec3(
            Dispatcher(), numElements, gradientBuilder->GetIpcGradient());

        if(maxGradient <= kProgressAccuracy){
            // reaching a stationary-point
            break;
        }


        double energyGain = ComputeUtilities::DotDvec3(Dispatcher(), numElements, 
            gradientBuilder->GetIpcGradient(), DX);

        if(energyGain > 0){
            std::cerr << "[IpcSolver::Integrate] DX is not a descent direction" << std::endl;
        }else if(std::abs(energyGain) < 1e-16){
            std::cerr << "[IpcSolver::Integrate] DX is orthogonal to the gradient" << std::endl;
        }else{
            // first order energy is decreasing
        }


        const auto& lineSearchResult = lineSearchModule->Search(ipcUtils->GetX(), DX, 
            0.667, stepSettings, potentialBuilder.get(), kPerformLineSearch);

        if(!lineSearchResult.GrabSuccess()){
            std::cerr << "[IpcSolver::Integrate] Line search failed to decrease energy, nit=" << solverIteration << std::endl;
            double maxDx = ComputeUtilities::MaxLengthDvec3(
                Dispatcher(), numElements, DX);
            std::cerr << "[IpcSolver::Integrate] maxDX(inf-norm)=" << maxDx << std::endl;
            std::cerr << "[IpcSolver::Integrate] maxGradient(inf-norm)=" << maxGradient << std::endl;
            std::cerr << "[IpcSolver::Integrate] first order energyGain=" << energyGain << std::endl;


            for(int i = 0; i < iterationEnergyies.size(); i++){
                double Eit = iterationEnergyies[i];

                if(i == 0){
                    std::cerr << "[IpcSolver::Integrate] (Start energy) nit=" << i << ", Enit=" << Eit << std::endl;
                }else if (i == iterationEnergyies.size() - 1){
                    std::cerr << "[IpcSolver::Integrate] (Final/Fail energy) nit=" << i << ", Enit=" << Eit << std::endl;
                }else{
                    std::cerr << "[IpcSolver::Integrate] nit=" << i << ", Enit=" << Eit << std::endl;
                }
            }

            lineSearchResult.PrintInfo();

            currentStatus = SolverStatus::FAIL;
            break;
        }

        const auto& LINE_DX = lineSearchModule->GrabTrialDX();

        ComputeUtilities::AddDvec3(Dispatcher(), LINE_DX, ipcUtils->GetX());
        
        solverIteration++;
    }

    
    if(currentStatus == SolverStatus::FAIL){
        double Efail = potentialBuilder->BuildPotentials(ipcUtils->GetX(), stepSettings);
        std::cerr << "[IpcSolver::Integrate] Solver failed to converge Ebegin=" << iterationEnergyies[0] << ", Efail(currentX)=" << Efail << std::endl;
    }else{
        if(solverIteration >= kMaxSolverIterations){
            std::cout << "[IpcSolver::Integrate] max solver iterations reached" << std::endl;
            currentStatus = SolverStatus::FAIL;
        }else{
            ipcUtils->FinishTimestep(
                POSITION, ipcUtils->GetX(), VELOCITY, INFO, stepSettings);
            currentStatus = SolverStatus::SUCCESS;
        }
    }

    std::cout << "[IpcSolver::/Integrate] nits=" << solverIteration << std::endl;

}

std::vector<dvec3> IpcSolver::GrabNodes() const {
    std::vector<dvec3> currentX;
    BufferManager()->getData(ipcUtils->GetX(), currentX);
    return currentX;
}
