#include "ipc_solver.h"
#include "activate_context.h"
#include "conjugate_minimizer.h"
#include "gradient_builder.h"
#include "hessian_builder.h"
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
   
    int numElements = BufferManager()->NumElements(POSITION);

    if(numElements <= 0){
        return;
    }

    ipcUtils->InitTimestep(POSITION, INFO);

    gradientBuilder->BuildGradients(stepSettings);
    hessianBuilder->BuildHessians(stepSettings.deltaTime);

    


}
