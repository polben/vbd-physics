#include "gradient_builder.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "ipc_utils.h"
#include "solver_module.h"

#include "ipc_solver.h"

GradientBuilder::GradientBuilder(IpcSolver* baseSolver) : IpcModule(baseSolver){

}

void GradientBuilder::ResetGradient(int numElements){
    IpcUtils* ipcUtils = ipcSolver->GetIpcUtils();
    ComputeBufferManager* bm = ipcSolver->BufferManager();
    ComputeDispatcher* dispatcher = ipcSolver->Dispatcher();

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numElements, bm);
    ComputeUtilities::ensureBuffer<dvec3>(GetBarrierGradient(), numElements, bm);
    
    DispatchConfig resetGradientConfig(numElements);
    resetGradientConfig.Buffer(GetPotentialGradient());
    resetGradientConfig.Buffer(GetBarrierGradient());
    resetGradientConfig.Uniform("numElements", (unsigned int)numElements);
    dispatcher->Dispatch("gradient_reset.comp", resetGradientConfig);

}

void GradientBuilder::InertalGradient(double deltatime){
    IpcUtils* ipcUtils = ipcSolver->GetIpcUtils();
    ComputeBufferManager* bm = ipcSolver->BufferManager();
    ComputeDispatcher* dispatcher = ipcSolver->Dispatcher();

    int numPositions = ipcSolver->BufferManager()->NumElements(ipcUtils->GetX());

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numPositions, bm);
    
    DispatchConfig inertalGradientConfig(numPositions);
    inertalGradientConfig.Buffer(ipcSolver->POSITION); //x0
    inertalGradientConfig.Buffer(ipcUtils->GetX()); //x
    inertalGradientConfig.Buffer(ipcUtils->GetM()); //m
    inertalGradientConfig.Buffer(ipcSolver->VELOCITY); //v0
    inertalGradientConfig.Buffer(GetPotentialGradient()); //g
    inertalGradientConfig.Uniform("numElements", (unsigned int)numPositions);
    inertalGradientConfig.Uniform("deltatime", (double)deltatime);
    dispatcher->Dispatch("gradient_inerta.comp", inertalGradientConfig);


}

void GradientBuilder::GravityGradient(double deltatime, dvec3 gravity){
    IpcUtils* ipcUtils = ipcSolver->GetIpcUtils();
    ComputeBufferManager* bm = ipcSolver->BufferManager();
    ComputeDispatcher* dispatcher = ipcSolver->Dispatcher();

    int numPositions = ipcSolver->BufferManager()->NumElements(ipcUtils->GetX());

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numPositions, bm);
    
    DispatchConfig gravityGradientConfig(numPositions);
    gravityGradientConfig.Buffer(ipcUtils->GetX()); //x
    gravityGradientConfig.Buffer(ipcUtils->GetM()); //m
    gravityGradientConfig.Buffer(GetPotentialGradient()); //g
    gravityGradientConfig.Uniform("numElements", (unsigned int)numPositions);
    gravityGradientConfig.Uniform("deltatime", (double)deltatime);
    gravityGradientConfig.Uniform("gravity", (dvec3)gravity);
    dispatcher->Dispatch("gradient_gravity.comp", gravityGradientConfig);


}