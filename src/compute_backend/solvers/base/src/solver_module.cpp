#include "solver_module.h"

#include "ipc_solver.h"

IpcModule::IpcModule(IpcSolver* ipcSolver){
    this->ipcSolver = ipcSolver;
    this->bm = ipcSolver->BufferManager();
    this->dp = ipcSolver->Dispatcher();
    this->ut = ipcSolver->GetIpcUtils();
}