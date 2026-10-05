#include "hessian_builder2.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "ipc_solver.h"
#include "ipc_utils.h"
#include "simulation_settings.h"
#include "solver_module.h"

HessianBuilder2::HessianBuilder2(IpcSolver* ipcSolver) : IpcModule(ipcSolver){
    builtHessians = 0;
}

void HessianBuilder2::BuildHessians(const SimulationSettings& stepSettings){
    builtHessians = 0;

    
    CopyTempHessians(
        BuildInertaHessians());

    CopyTempHessians(
        BuildGravityHessians());

    CopyTempHessians(
        BuildGroundFieldHessians(stepSettings.deltaTime, stepSettings.groundHeight, stepSettings.groundStiffness));
        

}

int HessianBuilder2::NumHessians(){
    return builtHessians;
}

void HessianBuilder2::CopyTempHessians(int copySize){
    if(copySize <= 0){
        return;
    }

    ComputeUtilities::ensureBuffer<idmat3>(H, builtHessians + copySize, BufferManager());
    
    DispatchConfig copyTempHessianConfig(copySize);
    copyTempHessianConfig.Buffer(TEMP_H);
    copyTempHessianConfig.Buffer(H);
    copyTempHessianConfig.Uniform("builtHessians", (unsigned int)builtHessians);
    copyTempHessianConfig.Uniform("copyHessians", (unsigned int)copySize);
    Dispatcher()->Dispatch("hessian_store.comp", copyTempHessianConfig);

    builtHessians += copySize;
}

int HessianBuilder2::BuildInertaHessians(){
    int numPositions = BufferManager()->NumElements(Utils()->GetX());

    ComputeUtilities::ensureBuffer<idmat3>(TEMP_H, numPositions, BufferManager());

    DispatchConfig inertaHessianConfig(numPositions);
    inertaHessianConfig.Buffer(Utils()->GetM());
    inertaHessianConfig.Buffer(TEMP_H);
    inertaHessianConfig.Uniform("numElements", (unsigned int)numPositions);
    Dispatcher()->Dispatch("hessian_inerta.comp", inertaHessianConfig);

    return numPositions;
}

int HessianBuilder2::BuildGroundFieldHessians(double deltatime, double groundHeight, double groundStiffness){
    int numPositions = BufferManager()->NumElements(Utils()->GetX());

    ComputeUtilities::ensureBuffer<idmat3>(TEMP_H, numPositions, BufferManager());

    DispatchConfig groundFieldHessianConfig(numPositions);
    groundFieldHessianConfig.Buffer(Utils()->GetX());
    groundFieldHessianConfig.Buffer(TEMP_H);
    groundFieldHessianConfig.Uniform("numElements", (unsigned int)numPositions);
    groundFieldHessianConfig.Uniform("deltatime", (double)deltatime);
    groundFieldHessianConfig.Uniform("groundHeight", (double)groundHeight);
    groundFieldHessianConfig.Uniform("groundStiffness", (double)groundStiffness);
    Dispatcher()->Dispatch("hessian_ground_field.comp", groundFieldHessianConfig);

    return numPositions;
}

int HessianBuilder2::BuildGravityHessians(){
    //2nd derivative of gravitational potential energy is zero
    return 0;
}