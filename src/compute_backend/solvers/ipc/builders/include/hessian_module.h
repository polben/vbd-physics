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
    const std::string& GrabCompactHessian(){ return kCOMPACT_HESSIANS; }

private:
    int builtHessians = 0;

    void ContractHessians(const std::string& SRC_HESSIANS, std::string& ORDERING, std::string& RANGES, const std::string& DST_HESSIANS);

    std::string kTMP_HESSIAN = "hessianModuleTemporaryHessianBuffer";
    std::string kCOMPACT_HESSIANS = "hessianModuleCompactHessianBuffer";

    
};