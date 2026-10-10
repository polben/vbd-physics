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

    while(solverIteration < kMaxSolverIterations){

        gradientBuilder->BuildGradients(stepSettings);
        hessianBuilder->BuildHessians(stepSettings);

        std::string DX;

        // Hx = -g
        const auto& solutionResult = minimizer->Solve(hessianBuilder->GetH(), gradientBuilder->GetIpcGradient(),
            1e-4, 1000);
        if(solutionResult == SolutionStatus::FAILURE){
            std::cerr << "[IpcSolver::Integrate] Barzilai Borwein fallback" << std::endl;
            barzilaiBorweinMinimizer->Minimize(ipcUtils->GetX(), gradientBuilder->GetIpcGradient(), solverIteration);
            DX = barzilaiBorweinMinimizer->GetDX();
        }else{
            DX = minimizer->GetDX();
        }
        
        double maxGradient = ComputeUtilities::MaxLengthDvec3(
            Dispatcher(), numElements, gradientBuilder->GetIpcGradient());

        if(maxGradient <= progressAccuracy){
            break;
        }
        

        const auto& lineSearchResult = lineSearchModule->Search(ipcUtils->GetX(), DX, 
            2.0 / 3.0, stepSettings, potentialBuilder.get(), kPerformLineSearch);

        if(lineSearchResult.GrabSuccess()){
            const auto& LINE_DX = lineSearchModule->GrabTrialDX();
            ComputeUtilities::AddDvec3(Dispatcher(), LINE_DX, ipcUtils->GetX());
            //lineSearchResult.PrintInfo();
        }else{
            std::cerr << "[IpcSolver::Integrate] Line search failed to decrease energy, nit=" << solverIteration << std::endl;
            lineSearchResult.PrintInfo();
            currentStatus = SolverStatus::FAIL;
            return;
        }
        
        
        solverIteration++;
    }

    
    if(solverIteration >= kMaxSolverIterations){
        std::cout << "[IpcSolver::Integrate] max solver iterations reached" << std::endl;
        currentStatus = SolverStatus::FAIL;
    }else{
        ipcUtils->FinishTimestep(
            POSITION, ipcUtils->GetX(), VELOCITY, stepSettings);
        currentStatus = SolverStatus::SUCCESS;
    }

    std::cout << "[IpcSolver::/Integrate] nits=" << solverIteration << std::endl;

}

std::vector<dvec3> IpcSolver::GrabNodes() const {
    std::vector<dvec3> currentX;
    BufferManager()->getData(ipcUtils->GetX(), currentX);
    return currentX;
}
