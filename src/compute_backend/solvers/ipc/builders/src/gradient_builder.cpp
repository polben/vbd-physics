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

void GradientBuilder::BuildGradients(const SimulationSettings& stepSettings){
    
    int numElements = BufferManager()->NumElements(Utils()->GetX());

    ResetGradient(numElements);

    InertalGradient(stepSettings.deltaTime);

    GravityGradient(stepSettings.deltaTime, stepSettings.gravity);

    SpringGradient(stepSettings.deltaTime);

    
    CombineGradients(numElements);
}

void GradientBuilder::CombineGradients(int numElements){
    ComputeUtilities::ensureBuffer<dvec3>(GetCombinedGradient(), numElements, BufferManager());

    DispatchConfig combineGradientsConfig(numElements);
    combineGradientsConfig.Buffer(GetPotentialGradient());
    combineGradientsConfig.Buffer(GetBarrierGradient());
    combineGradientsConfig.Buffer(GetCombinedGradient());
    combineGradientsConfig.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("gradient_combine.comp", combineGradientsConfig);
}

void GradientBuilder::ResetGradient(int numElements){

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numElements, BufferManager());
    ComputeUtilities::ensureBuffer<dvec3>(GetBarrierGradient(), numElements, BufferManager());
    
    DispatchConfig resetGradientConfig(numElements);
    resetGradientConfig.Buffer(GetPotentialGradient());
    resetGradientConfig.Buffer(GetBarrierGradient());
    resetGradientConfig.Uniform("numElements", (unsigned int)numElements);
    Dispatcher()->Dispatch("gradient_reset.comp", resetGradientConfig);

}

void GradientBuilder::InertalGradient(double deltatime){

    int numPositions = ipcSolver->BufferManager()->NumElements(Utils()->GetX());

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numPositions, BufferManager());
    
    DispatchConfig inertalGradientConfig(numPositions);
    inertalGradientConfig.Buffer(ipcSolver->POSITION); //x0
    inertalGradientConfig.Buffer(Utils()->GetX()); //x
    inertalGradientConfig.Buffer(Utils()->GetM()); //m
    inertalGradientConfig.Buffer(ipcSolver->VELOCITY); //v0
    inertalGradientConfig.Buffer(GetPotentialGradient()); //g
    inertalGradientConfig.Uniform("numElements", (unsigned int)numPositions);
    inertalGradientConfig.Uniform("deltatime", (double)deltatime);
    Dispatcher()->Dispatch("gradient_inerta.comp", inertalGradientConfig);


}

void GradientBuilder::GravityGradient(double deltatime, dvec3 gravity){

    int numPositions = ipcSolver->BufferManager()->NumElements(Utils()->GetX());

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numPositions, BufferManager());
    
    DispatchConfig gravityGradientConfig(numPositions);
    gravityGradientConfig.Buffer(Utils()->GetX()); //x
    gravityGradientConfig.Buffer(Utils()->GetM()); //m
    gravityGradientConfig.Buffer(GetPotentialGradient()); //g
    gravityGradientConfig.Uniform("numElements", (unsigned int)numPositions);
    gravityGradientConfig.Uniform("deltatime", (double)deltatime);
    gravityGradientConfig.Uniform("gravity", (dvec3)gravity);
    Dispatcher()->Dispatch("gradient_gravity.comp", gravityGradientConfig);
}

void GradientBuilder::SpringGradient(double deltatime){
    return;
}
