#pragma once


#include "compute_dispatcher.h"
#include "solver_module.h"

class BaseAlgorithm : public IpcModule{
public:
    BaseAlgorithm(IpcSolver* solver);

protected:
    ComputeDispatcher* Dispatcher(){ return dispatcher; }

private:
    ComputeDispatcher* dispatcher;
};