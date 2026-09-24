#pragma once


#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "ipc_utils.h"
#include "solver_module.h"
#include <string>

class HessianBuilder2 : public IpcModule{
public:
    HessianBuilder2(IpcSolver* ipcSolver);

    void BuildHessians(double deltatime);
    
    int NumHessians();
    void CopyTempHessians(int copySize);

    [[nodiscard]]
    int BuildInertaHessians();
    [[nodiscard]]
    int BuildGravityHessians();
    [[nodiscard]]
    int BuildSpringHessians();
    [[nodiscard]]
    int BuildBarrierHessians();

    const std::string& GetH(){ return H; }
    const std::string& GetTempH(){ return TEMP_H; }

private:
    int builtHessians = 0;

    std::string H = "hessianBuilderHessianEntries";
    std::string TEMP_H = "hessianBuilderHessianTemporaryEntries";

    
};