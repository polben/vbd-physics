#include "ipc_utils.h"
#include "compute_buffer_manager.h"

#include "compute_utilities.h"
#include "dispatch_config.h"
#include "ipc_solver.h"
#include "shread_math.h"
#include "simulation_settings.h"
#include "solver_module.h"

IpcUtils::IpcUtils(IpcSolver* solver) : IpcModule(solver){
}

void IpcUtils::InitTimestep(
    const std::string& X0,
    const std::string& INFOS
){

    startComputeDuration();

    ComputeBufferManager* bm = ipcSolver->BufferManager();
    int numPositions = bm->NumElements(X0);

    ComputeUtilities::ensureBuffer<dvec3>(
        X,
        numPositions,
        bm
    );

    ComputeUtilities::ensureBuffer<double>(
        M,
        numPositions,
        bm
    );

    ComputeUtilities::ensureBuffer<dvec3>(ipcSolver->VELOCITY, numPositions, BufferManager());

    DispatchConfig initIpcConfig(numPositions);
    initIpcConfig.Buffer(X0);
    initIpcConfig.Buffer(X);
    initIpcConfig.Buffer(INFOS);
    initIpcConfig.Buffer(M);
    initIpcConfig.Buffer(ipcSolver->VELOCITY);
    initIpcConfig.Uniform("numElements", (unsigned int)numPositions);
    initIpcConfig.Uniform("kMaxMass", (double)SharedMath::kMaxMass);
    ipcSolver->Dispatcher()->Dispatch("init_ipc.comp", initIpcConfig);

    endComputeDuration();

}

void IpcUtils::FinishTimestep(const std::string& X0, const std::string& X, const std::string& V0, const std::string& INFOS, const SimulationSettings& stepSettings){
    
    startComputeDuration();

    ComputeBufferManager* bm = ipcSolver->BufferManager();
    int numPositions = bm->NumElements(X0);
    
    DispatchConfig finishIcpConfig(numPositions);
    finishIcpConfig.Buffer(X0);
    finishIcpConfig.Buffer(V0);
    finishIcpConfig.Buffer(X);
    finishIcpConfig.Buffer(INFOS);
    finishIcpConfig.Uniform("numElements", (unsigned int)numPositions);
    finishIcpConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    ipcSolver->Dispatcher()->Dispatch("finish_ipc.comp", finishIcpConfig);

    endComputeDuration();
}