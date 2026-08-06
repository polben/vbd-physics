#include "ipc_solver.h"
#include "simulation_container.h"
#include <vector>


IpcSolver::IpcSolver(SimulationContainer* simContainer) : SolverBase(simContainer){
    this->simContainer = simContainer;

}

void IpcSolver::Integrate(SimulationSettings& stepSettings) {

    std::vector<float3> positions;
    simContainer->GetBufferManager()->getData(std::string(simContainer->POSITION_BUFFER), positions);
    for(int i = 0; i <positions.size(); i++){
        positions[i] += float3::One * 0.01f;
    }

    simContainer->GetBufferManager()->setData(std::string(simContainer->POSITION_BUFFER), positions);
}
