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

    void GpuInverseDiagonal(int numNodes, std::string COMPACT_HESSIANS);
    void CpuInverseDiagonal(int numNodes, std::string COMPACT_HESSIANS);


    const std::string& GrabTmpHessian(){ return kTMP_HESSIAN; }
    const std::string& GrabCompactHessian(){ return kCOMPACT_HESSIANS; }
    const std::string& GrabInverseDiagonal(){ return kINVERSE_DIAGONAL; }

private:
    int builtHessians = 0;

    void ContractHessians(std::string& SRC_HESSIANS, std::string& SRC_HESSIAN_HASHES, const std::string& DST_HESSIANS);

    std::string kTMP_HESSIAN = "hessianModuleTemporaryHessianBuffer";
    std::string kCOMPACT_HESSIANS = "hessianModuleCompactHessianBuffer";
    std::string kINVERSE_DIAGONAL = "hessianModuleTmpInverseDiagonalBuffer";

    
};