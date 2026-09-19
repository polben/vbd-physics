#include "ipc_solver.h"
#include "activate_context.h"
#include "gradient_builder.h"
#include "hessian_builder.h"
#include "newton_solver.h"
#include <memory>


IpcSolver::IpcSolver(OpenglContext* ctx) : SolverBase(ctx){

    ActivateContext act(ctx);

    this->ipcUtils = std::make_unique<IpcUtils>(this);
    this->potentialBuilder = std::make_unique<PotentialBuilder>(this);
    this->gradientBuilder = std::make_unique<GradientBuilder>(this);
    //this->hessianBuilder = std::make_unique<HessianBuilder>(this);
    this->newtonSolver = std::make_unique<NewtonSolver>(this);
}

void IpcSolver::Integrate(SimulationSettings& stepSettings, GraphicsData* debugData){
   
    ipcUtils->InitTimestep(POSITION, INFO);



}
