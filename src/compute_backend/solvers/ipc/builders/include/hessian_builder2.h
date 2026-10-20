#pragma once


#include "ipc_utils.h"
#include "simulation_settings.h"
#include "solver_module.h"
#include <string>

class HessianBuilder2 : public IpcModule{
public:
    HessianBuilder2(IpcSolver* ipcSolver);

    void BuildHessians(const SimulationSettings& stepSettings);
    
    int NumHessians();
    void CopyTempHessians(int copySize);

    [[nodiscard]]
    int BuildInertaHessians();
    [[nodiscard]]
    int BuildGravityHessians();
    [[nodiscard]]
    int BuildGroundFieldHessians(double deltatime, double groundHeight, double groundStiffness);
    [[nodiscard]]
    int BuildSpringHessians(double deltatime, double springStiffness);
    [[nodiscard]]
    int BuildBarrierHessians();
    [[nodiscard]]
    int VolumeHessians(const std::string& X, const std::string& TETS, double deltatime, double volumeStiffness);
    [[nodiscard]]
    int VolumeBarrierHessians(const std::string& X, const std::string& TETS, double deltatime, double volumebarrierepsilon, double volumebarrierstiffness);
    [[nodiscard]]
    int BuildGrabHessians(const std::string& X, const std::string& GRAB_CONSTRAINTS, double deltatime, double grabstiffness);

    const std::string& GetH(){ return H; }
    const std::string& GetTempH(){ return TEMP_H; }

private:
    int builtHessians = 0;

    std::string H = "hessianBuilderHessianEntries";
    std::string TEMP_H = "hessianBuilderHessianTemporaryEntries";

    
};