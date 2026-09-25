#include "ipc_solver.h"
#include "activate_context.h"
#include "compute_utilities.h"
#include "conjugate_minimizer.h"
#include "gradient_builder.h"
#include <memory>


IpcSolver::IpcSolver(OpenglContext* ctx) : SolverBase(ctx){

    ActivateContext act(ctx);

    this->ipcUtils = std::make_unique<IpcUtils>(this);
    this->potentialBuilder = std::make_unique<PotentialBuilder>(this);
    this->gradientBuilder = std::make_unique<GradientBuilder>(this);
    this->hessianBuilder = std::make_unique<HessianBuilder2>(this);
    
    this->minimizer = std::make_unique<ConjugateMinimizer>(Dispatcher());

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


    int newtonIteration = 0;

    while(newtonIteration < maxNewtonIterations){

        gradientBuilder->BuildGradients(stepSettings);
        hessianBuilder->BuildHessians(stepSettings);

        // Hx = -g
        minimizer->Solve(hessianBuilder->GetH(), gradientBuilder->GetIpcGradient());

        auto DX = minimizer->GetDX();

        double maxDisplacement = ComputeUtilities::MaxLengthDvec3(
            Dispatcher(), numElements, DX);

        if(maxDisplacement <= progressAccuracy){
            break;
        }
        
        ComputeUtilities::AddDvec3(Dispatcher(), DX, ipcUtils->GetX());
        
        newtonIteration++;
    }

    std::cout << "nits=" << newtonIteration << std::endl;
    
    if(newtonIteration >= maxNewtonIterations){
        std::cerr << "max newton iterations reached\n";
        currentStatus = SolverStatus::FAIL;

    }else{
        ipcUtils->FinishTimestep(
            POSITION, ipcUtils->GetX(), VELOCITY, stepSettings);
        currentStatus = SolverStatus::SUCCESS;
    }

}

