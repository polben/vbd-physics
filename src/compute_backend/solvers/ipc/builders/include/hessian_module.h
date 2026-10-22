#pragma once


#include "ipc_utils.h"
#include "simulation_settings.h"
#include "solver_module.h"
#include <string>

class HessianModule : public IpcModule{
public:
    HessianModule(IpcSolver* ipcSolver);


    int GpuHessians(const SimulationSettings& stepSettings);
    int CpuHessians(const SimulationSettings& stepSettings);

    const std::string& GrabTmpHessian(){ return kTMP_HESSIAN; }

private:
    int builtHessians = 0;

    std::string kTMP_HESSIAN = "hessianModuleTemporaryHessianBuffer";

    
};