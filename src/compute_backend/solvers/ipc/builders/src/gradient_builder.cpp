#include "gradient_builder.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "ipc_utils.h"
#include "logging.h"
#include "solver_module.h"

#include "ipc_solver.h"

GradientBuilder::GradientBuilder(IpcSolver* baseSolver) : IpcModule(baseSolver){

}

void GradientBuilder::BuildGradients(const SimulationSettings& stepSettings){
    
    int numElements = BufferManager()->NumElements(Utils()->GetX());

    ResetGradient(numElements);

    InertalGradient(stepSettings.deltaTime);

    GravityGradient(stepSettings.deltaTime, stepSettings.gravity);

    SpringGradient(stepSettings.deltaTime, stepSettings.springStiffness);

    GroundFieldGradient(stepSettings.deltaTime, stepSettings.groundHeight, stepSettings.groundStiffness);
    
    CombineGradients(numElements);
}

void GradientBuilder::CombineGradients(int numElements){
    ComputeUtilities::ensureBuffer<dvec3>(GetIpcGradient(), numElements, BufferManager());

    DispatchConfig combineGradientsConfig(numElements);
    combineGradientsConfig.Buffer(GetPotentialGradient());
    combineGradientsConfig.Buffer(GetBarrierGradient());
    combineGradientsConfig.Buffer(GetIpcGradient());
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

void GradientBuilder::SpringGradient(double deltatime, double springStiffness){
    int numSprings = ipcSolver->BufferManager()->NumElements(ipcSolver->DISTANCE);
    int numNodes = ipcSolver->BufferManager()->NumElements(Utils()->GetX());

    std::string NODAL_SPRING_GRADIENTS = "gradientBuilderSpringNodeGradients";
    std::string NODAL_INDICES = "gradientBuilderSpringGradientNodeIdx";
    // for each spring potential (2nodes) emmit 1-1 potential and 1-1 idx of the given node

    const int kNumSpringNodals = numSprings * 2;
    ComputeUtilities::ensureBuffer<dvec3>(NODAL_SPRING_GRADIENTS, kNumSpringNodals, BufferManager());
    ComputeUtilities::ensureBuffer<unsigned int>(NODAL_INDICES, kNumSpringNodals, BufferManager());

    DispatchConfig springGradientConfig(numSprings);
    springGradientConfig.Buffer(ipcSolver->DISTANCE); // springs
    springGradientConfig.Buffer(Utils()->GetX()); //x
    springGradientConfig.Buffer(NODAL_SPRING_GRADIENTS); //g
    springGradientConfig.Buffer(NODAL_INDICES); // indices
    springGradientConfig.Uniform("numSprings", (unsigned int)numSprings);
    springGradientConfig.Uniform("deltatime", (double)deltatime);
    springGradientConfig.Uniform("springStiffness", (double)springStiffness);
    Dispatcher()->Dispatch("gradient_spring.comp", springGradientConfig);

    std::string NODAL_ORDERING = "springGradientReorderIndices";
    ComputeUtilities::ensureBuffer<unsigned int>(NODAL_ORDERING, kNumSpringNodals, BufferManager());
    ComputeUtilities::IndexBuffer(NODAL_ORDERING, Dispatcher());

    ComputeUtilities::Radix(NODAL_INDICES, NODAL_ORDERING, Dispatcher(), kNumSpringNodals);
    // 0,0,0,0,0,1,1,3,3,4,5,6...

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numNodes, BufferManager());

    DispatchConfig sumNodalGradientsConfig(numNodes);
    sumNodalGradientsConfig.Buffer(NODAL_INDICES);
    sumNodalGradientsConfig.Buffer(NODAL_ORDERING);
    sumNodalGradientsConfig.Buffer(NODAL_SPRING_GRADIENTS);
    sumNodalGradientsConfig.Buffer(POTENTIAL_GRADIENT);
    sumNodalGradientsConfig.Uniform("numElements", (unsigned int)numNodes);
    sumNodalGradientsConfig.Uniform("maxIdx", (unsigned int)kNumSpringNodals);
    Dispatcher()->Dispatch("condense_spring_gradient.comp", sumNodalGradientsConfig);

}

void GradientBuilder::GroundFieldGradient(double deltatime, double groundHeight, double groundStiffness){
    int numPositions = ipcSolver->BufferManager()->NumElements(Utils()->GetX());

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numPositions, BufferManager());
    
    DispatchConfig groundFieldGradient(numPositions);
    groundFieldGradient.Buffer(Utils()->GetX()); //x
    groundFieldGradient.Buffer(GetPotentialGradient()); //g
    groundFieldGradient.Uniform("numElements", (unsigned int)numPositions);
    groundFieldGradient.Uniform("deltatime", (double)deltatime);
    groundFieldGradient.Uniform("groundStiffness", (double)groundStiffness);
    groundFieldGradient.Uniform("groundHeight", (double)groundHeight);
    Dispatcher()->Dispatch("gradient_ground_field.comp", groundFieldGradient);
}


void GradientBuilder::ContractGradients(std::string& SRC_GRADIENTS, std::string& SRC_INDICES, const std::string& DST_GRADIENTS){
    int numGradientsSrc = BufferManager()->NumElements(SRC_GRADIENTS);
    int numIndicesSrc = BufferManager()->NumElements(SRC_INDICES);
    int numGradientsDst = BufferManager()->NumElements(DST_GRADIENTS);

    if(numGradientsSrc != numIndicesSrc){
        LOG_ERROR() << "Contract gradients invalid parameters";
        return;
    }

    std::string ORDERING = "gradientBuilderGradientOrdering";
    ComputeUtilities::ensureBuffer<unsigned int>(ORDERING, numGradientsSrc, BufferManager());
    ComputeUtilities::IndexBuffer(ORDERING, Dispatcher());

    ComputeUtilities::Radix(SRC_INDICES, ORDERING, Dispatcher(), numIndicesSrc);


}

