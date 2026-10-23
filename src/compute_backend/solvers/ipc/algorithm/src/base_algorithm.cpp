#include "base_algorithm.h"
#include "solver_module.h"
#include "ipc_solver.h"

BaseAlgorithm::BaseAlgorithm(IpcSolver* solver) : IpcModule(solver){
    this->dispatcher = solver->Dispatcher();
}
