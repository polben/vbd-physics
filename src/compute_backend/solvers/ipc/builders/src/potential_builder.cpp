#include "potential_builder.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "ipc_utils.h"
#include "solver_base.h"
#include "solver_module.h"

#include "ipc_solver.h"

PotentialBuilder::PotentialBuilder(IpcSolver* solver) : IpcModule(solver){
    
}

double PotentialBuilder::IncrementalPotential(const SimulationSettings& stepSettings){
    auto x = ipcSolver->GetIpcUtils()->GetX();

    int numNodes = ipcSolver->BufferManager()->NumElements(x);

    ComputeUtilities::ensureBuffer<double>(E, numNodes, ipcSolver->BufferManager());

    auto x0 = ipcSolver->POSITION;
    auto edges = ipcSolver->EDGES;
    auto springs = ipcSolver->DISTANCE;
    auto pinfos = ipcSolver->INFO;
    auto v0 = ipcSolver->VELOCITY;

    InertalPotential(
        x,
        x0,
        v0,
        ipcSolver->GetIpcUtils()->GetM()
    );

    GravitationalPotential(
        x,
        stepSettings.gravity
    );

    return 0;
}

void PotentialBuilder::InertalPotential(
    const std::string& x,
    const std::string& x0,
    const std::string& v0,
    const std::string& masses
){

}

void PotentialBuilder::GravitationalPotential(
    const std::string& x,
    const dvec3& gravity
){

    int numElements = ipcSolver->BufferManager()->NumElements(x);
    ComputeUtilities::ensureBuffer<double>(E, numElements, ipcSolver->BufferManager());


    DispatchConfig gravityPotentialConfig(numElements);
    gravityPotentialConfig.Buffer(x);
    gravityPotentialConfig.Buffer(E);
    gravityPotentialConfig.Uniform("numElements", (unsigned int)numElements);
    gravityPotentialConfig.Uniform("gravity", (dvec3)gravity);
    ipcSolver->Dispatcher()->Dispatch("potential_gravity.comp", gravityPotentialConfig);
    

}