#pragma once


#include "ipc_utils.h"
#include "simulation_settings.h"
#include "solver_module.h"
#include <string>
#include <vector>



class HessianModule : public IpcModule{
public:
    HessianModule(IpcSolver* ipcSolver);


    int GpuHessians(const SimulationSettings& stepSettings, const std::string& EXPANDED_HESSIAN);
    [[nodiscard]]
    std::vector<idmat3> CpuHessians(const SimulationSettings& stepSettings);

    void GpuInverseDiagonal(int numNodes, std::string COMPACT_HESSIANS, std::string INV_DIAG_OUT);
    [[nodiscard]]
    std::vector<idmat3> CpuInverseDiagonal(const std::vector<idmat3>& matrix);

    void GpuLUFactorize(std::string COMPACT_HESSIANS, std::string LU_OUT);
    [[nodiscard]]
    std::vector<idmat3> CpuLUFactorize(const std::vector<idmat3>& matrix);

    [[nodiscard]]
    std::vector<idmat3> ContractHessiansCpu(const std::vector<idmat3>& EXPANDED_HESSIAN, bool average = false);
    void ContractHessians(const std::string& EXPANDED_HESSIAN, const std::string& COMPACT_HESSIANS);

    void ProjectToPsdGpu(const std::string& ELEMENT_HESSIANS);
    void ProjectToPSDCpuEigen(std::vector<idmat3>& elementHessians);
    void ProjectToPSDCpuShared(std::vector<idmat3>& elementHessians);
    void InvertCpu(std::vector<idmat3>& elementHessians);

    void CreateHessianImage(const std::vector<idmat3>& elementHessians);
private:
    int builtHessians = 0;


    
};