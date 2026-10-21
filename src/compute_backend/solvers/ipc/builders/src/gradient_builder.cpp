#include "gradient_builder.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "ipc_utils.h"
#include "logging.h"
#include "simulation_settings.h"
#include "solver_module.h"

#include "ipc_solver.h"
#include <vector>

GradientBuilder::GradientBuilder(IpcSolver* baseSolver) : IpcModule(baseSolver){

}

void GradientBuilder::BuildGradients(const SimulationSettings& stepSettings){
    
    int numElements = BufferManager()->NumElements(Utils()->GetX());

    ResetGradient(numElements);

    if(SimulationSettings::doInerta){
        InertalGradient(stepSettings.deltaTime);
    }

    if(SimulationSettings::doGravity){
        GravityGradient(stepSettings.deltaTime, stepSettings.gravity);
    }

    if(SimulationSettings::doGroundField){
        GroundFieldGradient(stepSettings.deltaTime, stepSettings.groundHeight, stepSettings.groundStiffness);
    }

    if(SimulationSettings::doSprings){
        SpringGradient(stepSettings.deltaTime, stepSettings.springStiffness);
    }
    
    if(SimulationSettings::doVolume){
        if(BufferManager()->NumElements(ipcSolver->TETRAS) > 0){
            VolumeGradient(Utils()->GetX(), ipcSolver->TETRAS, stepSettings.deltaTime, stepSettings.volumeStiffness);
        }
        if(BufferManager()->NumElements(ipcSolver->TETRAS) > 0){
            VolumeBarrierGradient(Utils()->GetX(), ipcSolver->TETRAS, stepSettings.deltaTime, stepSettings.volumebarrierepsilon, stepSettings.volumebarriersiffness);
        }
    }

    const std::string& kGRAB_CONSTRAINTS = ipcSolver->GrabConstraintsBuffer();
    int numGrabConstraints = BufferManager()->NumElements(kGRAB_CONSTRAINTS);

    if(numGrabConstraints > 0){
        GrabGradient(Utils()->GetX(), kGRAB_CONSTRAINTS, stepSettings.deltaTime, stepSettings.grabstiffness);
    }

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

    std::string ordering;
    std::string ranges;
    int numRanges;

    // note: hessian vector product also calls contraction. if the ensure buffer doesnt reset element size (previous commit) this will report an issue in ContractGradients
    ComputeUtilities::RangeContraction(NODAL_INDICES, &ranges, &numRanges, Dispatcher(), &ordering);

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numNodes, BufferManager());

    ContractGradients(NODAL_SPRING_GRADIENTS, ordering, ranges, GetPotentialGradient());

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

void GradientBuilder::VolumeGradient(const std::string& X, const std::string& TETS, double deltatime, double volumeStiffness){
    int numTets = BufferManager()->NumElements(TETS);
    int numNodes = BufferManager()->NumElements(X);

    if(numTets <= 0){
        LOG_WARN() << "No tetrahedron added, but volume gradient is dispatched";
    }

    std::string NODE_GRADIENTS = "gradientBuilderVolumeGradients";
    std::string NODE_INDICES = "gradientBuilderVolumeIndices";

    ComputeUtilities::ensureBuffer<dvec3>(NODE_GRADIENTS, numTets * 4, BufferManager());
    ComputeUtilities::ensureBuffer<unsigned int>(NODE_INDICES, numTets * 4, BufferManager());

    DispatchConfig volumeGradientConfig(numTets);
    volumeGradientConfig.Buffer(X);
    volumeGradientConfig.Buffer(TETS);
    volumeGradientConfig.Buffer(NODE_GRADIENTS);
    volumeGradientConfig.Buffer(NODE_INDICES);
    volumeGradientConfig.Uniform("numtets", (unsigned int)numTets);
    volumeGradientConfig.Uniform("deltatime", (double)deltatime);
    volumeGradientConfig.Uniform("volumestiffness", (double)volumeStiffness);
    Dispatcher()->Dispatch("gradient_volume.comp", volumeGradientConfig);

    std::string permutation;
    std::string ranges;
    int numRanges;

    ComputeUtilities::RangeContraction(NODE_INDICES, &ranges, &numRanges, Dispatcher(), &permutation);

    ComputeUtilities::ensureBuffer<dvec3>(GetPotentialGradient(), numNodes, BufferManager());

    ContractGradients(NODE_GRADIENTS, permutation, ranges, GetPotentialGradient());

}

void GradientBuilder::VolumeBarrierGradient(const std::string& X, const std::string& TETS, double deltatime, double volumebarrierepsilon, double volumebarrierstiffness){
    int numTets = BufferManager()->NumElements(TETS);
    int numNodes = BufferManager()->NumElements(X);

    if(numTets <= 0){
        LOG_WARN() << "No tetrahedron added, but volume gradient is dispatched";
    }

    std::string NODE_GRADIENTS = "gradientBuilderVolumeGradients";
    std::string NODE_INDICES = "gradientBuilderVolumeIndices";

    ComputeUtilities::ensureBuffer<dvec3>(NODE_GRADIENTS, numTets * 4, BufferManager());
    ComputeUtilities::ensureBuffer<unsigned int>(NODE_INDICES, numTets * 4, BufferManager());

    DispatchConfig volumeGradientConfig(numTets);
    volumeGradientConfig.Buffer(X);
    volumeGradientConfig.Buffer(TETS);
    volumeGradientConfig.Buffer(NODE_GRADIENTS);
    volumeGradientConfig.Buffer(NODE_INDICES);
    volumeGradientConfig.Uniform("numtets", (unsigned int)numTets);
    volumeGradientConfig.Uniform("deltatime", (double)deltatime);
    volumeGradientConfig.Uniform("volumebarrierepsilon", (double)volumebarrierepsilon);
    volumeGradientConfig.Uniform("volumebarrierstiffness", (double)volumebarrierstiffness);
    Dispatcher()->Dispatch("gradient_volume_barrier.comp", volumeGradientConfig);

    std::string permutation;
    std::string ranges;
    int numRanges;

    ComputeUtilities::RangeContraction(NODE_INDICES, &ranges, &numRanges, Dispatcher(), &permutation);

    ComputeUtilities::ensureBuffer<dvec3>(GetBarrierGradient(), numNodes, BufferManager());

    ContractGradients(NODE_GRADIENTS, permutation, ranges, GetBarrierGradient());

}


// todo: important: bug: if some elements are deleted from the simulation, input buffers will report unchanged sizes, unless num elements explicitly track it in buffer manager

void GradientBuilder::ContractGradients(std::string& SRC_GRADIENTS, std::string& ORDERING, std::string& RANGES, const std::string& DST_GRADIENTS){
    int numGradientsSrc = BufferManager()->NumElements(SRC_GRADIENTS);
    int numOrdering = BufferManager()->NumElements(ORDERING);
    int numRanges = BufferManager()->NumElements(RANGES);
    int numGradientsDst = BufferManager()->NumElements(DST_GRADIENTS);
    
    if(numGradientsSrc != numOrdering){
        LOG_ERROR() << "Contract gradients: numOrdering=" << numOrdering << ", numGradientsSrc=" << numGradientsSrc;
        return;
    }

    if(numRanges > numGradientsSrc){
        LOG_ERROR() << "Contract gradients invalid parameters: Ranges";
        return;
    }


    DispatchConfig gradientContractionConfig(numRanges);
    gradientContractionConfig.Buffer(SRC_GRADIENTS);
    gradientContractionConfig.Buffer(ORDERING);
    gradientContractionConfig.Buffer(RANGES);
    gradientContractionConfig.Buffer(DST_GRADIENTS);
    gradientContractionConfig.Uniform("numRanges", (unsigned int)numRanges);
    gradientContractionConfig.Uniform("maxSrcGradients", (unsigned int)numGradientsSrc);
    Dispatcher()->Dispatch("gradient_contract.comp", gradientContractionConfig);

}

void GradientBuilder::GrabGradient(const std::string& X, const std::string& GRAB_CONSTRAINTS, double deltatime, double grabstiffness){

    int numgrabs = BufferManager()->NumElements(GRAB_CONSTRAINTS);
    int numPositions = BufferManager()->NumElements(X);

    if(numgrabs <= 0){
        LOG_ERROR() << "[GradientBuilder::GrabGradient] No grab constraints in grab buffer";
        return;
    }

    
    DispatchConfig grabGradientConfig(numgrabs);
    grabGradientConfig.Buffer(X); //x
    grabGradientConfig.Buffer(GRAB_CONSTRAINTS); // constraints
    grabGradientConfig.Buffer(GetPotentialGradient()); //g
    grabGradientConfig.Uniform("numgrabs", (unsigned int)numgrabs);
    grabGradientConfig.Uniform("deltatime", (double)deltatime);
    grabGradientConfig.Uniform("grabstiffness", (double)grabstiffness);
    Dispatcher()->Dispatch("gradient_grab.comp", grabGradientConfig);


}

void GradientBuilder::Negate(const std::string& GRADIENT, const std::string& DESCENT_BUFFER){
    int numElements = BufferManager()->NumElements(GRADIENT);

    ComputeUtilities::ensureBuffer<dvec3>(DESCENT_BUFFER, numElements, BufferManager());


    DispatchConfig negateConfig(numElements);
    negateConfig.Buffer(GRADIENT);
    negateConfig.Buffer(DESCENT_BUFFER);
    negateConfig.Uniform("numelements", (unsigned int)numElements);
    Dispatcher()->Dispatch("gradient_negate.comp", negateConfig);
}
