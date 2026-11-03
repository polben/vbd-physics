#include "gradient_builder.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "ipc_derivatives.h"
#include "ipc_utils.h"
#include "logging.h"
#include "simulation_settings.h"
#include "solver_module.h"

#include "ipc_solver.h"
#include <chrono>
#include <vector>

GradientBuilder::GradientBuilder(IpcSolver* baseSolver) : IpcModule(baseSolver){

}

void GradientBuilder::GpuGradients(const SimulationSettings& stepSettings){

    startComputeDuration();

    unsigned int numnodes = BufferManager()->NumElements(Utils()->GetX());
    unsigned int numsprings = BufferManager()->NumElements(ipcSolver->DISTANCE);
    unsigned int numtets = BufferManager()->NumElements(ipcSolver->TETRAS);
    unsigned int numgrabs = BufferManager()->NumElements(ipcSolver->GrabConstraintsBuffer());

    struct gradienttype
    {
        unsigned int offset;
        unsigned int count;
    };

    gradienttype gradientTypes[] = {
        {0, numnodes * 1},        // 0: Nodal potentials (and grabs <= nodes)
        {0, numgrabs * 1},        // 0: Grab gradients xd
        {0, SimulationSettings::doSprings ? numsprings * 2 : 0},      // 1: Spring elements
        {0, SimulationSettings::doVolume ? numtets * 4 : 0},         // 2: Volume elements
    };

    // Calculate exclusive prefix sums and total buffer size
    unsigned int total = 0;

    for (auto& p : gradientTypes)
    {
        p.offset = total;
        total += p.count;
    }

    std::string kNODE_IDX_BUFFER = "gradientBuilderNodeIndexBuffer";

    ComputeUtilities::ensureBuffer<dvec3>(kTMP_GRADIENT, total, BufferManager());
    ComputeUtilities::ensureBuffer<unsigned int>(kNODE_IDX_BUFFER, total, BufferManager());

    if(numnodes > 0){
        DispatchConfig nodalGradientConfig(numnodes);
        nodalGradientConfig.Buffer(ipcSolver->POSITION);
        nodalGradientConfig.Buffer(Utils()->GetX());
        nodalGradientConfig.Buffer(ipcSolver->GetIpcUtils()->GetM());
        nodalGradientConfig.Buffer(ipcSolver->VELOCITY);
        nodalGradientConfig.Buffer(kTMP_GRADIENT);
        nodalGradientConfig.Buffer(kNODE_IDX_BUFFER);
        nodalGradientConfig.Uniform("numnodes", numnodes);
        nodalGradientConfig.Uniform("deltatime", stepSettings.deltaTime);
        nodalGradientConfig.Uniform("gravity", (dvec3)stepSettings.gravity);
        nodalGradientConfig.Uniform("groundheight", stepSettings.groundHeight);
        nodalGradientConfig.Uniform("groundstiffness", stepSettings.groundStiffness);
        nodalGradientConfig.Uniform("idxstart", gradientTypes[0].offset);
        nodalGradientConfig.Uniform("doinerta", (unsigned int)(SimulationSettings::doInerta ? 1 : 0));
        nodalGradientConfig.Uniform("dogravity", (unsigned int)(SimulationSettings::doGravity ? 1 : 0));
        nodalGradientConfig.Uniform("dogroundfield", (unsigned int)(SimulationSettings::doGroundField ? 1 : 0));
        Dispatcher()->Dispatch("gradient_nodal.comp", nodalGradientConfig);
    }

    if(numgrabs > 0){
        DispatchConfig grabGradientConfig(numgrabs);
        grabGradientConfig.Buffer(Utils()->GetX());
        grabGradientConfig.Buffer(ipcSolver->GrabConstraintsBuffer());
        grabGradientConfig.Buffer(kTMP_GRADIENT);
        grabGradientConfig.Buffer(kNODE_IDX_BUFFER);
        grabGradientConfig.Uniform("numgrabs", numgrabs);
        grabGradientConfig.Uniform("deltatime", stepSettings.deltaTime);
        grabGradientConfig.Uniform("grabstiffness", stepSettings.grabstiffness);
        grabGradientConfig.Uniform("idxstart", gradientTypes[1].offset);
        Dispatcher()->Dispatch("gradient_grab.comp", grabGradientConfig);
    }

    if(SimulationSettings::doSprings && numsprings > 0){
        DispatchConfig springGradientConfig(numsprings);
        springGradientConfig.Buffer(Utils()->GetX()); //x
        springGradientConfig.Buffer(ipcSolver->DISTANCE); // springs
        springGradientConfig.Buffer(kTMP_GRADIENT);
        springGradientConfig.Buffer(kNODE_IDX_BUFFER);
        springGradientConfig.Uniform("numsprings", (unsigned int)numsprings);
        springGradientConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
        springGradientConfig.Uniform("springstiffness", (double)stepSettings.springStiffness);
        springGradientConfig.Uniform("idxstart", (unsigned int)gradientTypes[2].offset);
        Dispatcher()->Dispatch("gradient_spring.comp", springGradientConfig);
    }

    if(SimulationSettings::doVolume && numtets > 0){
        DispatchConfig tetrahedralGradientConfig(numtets);
        tetrahedralGradientConfig.Buffer(Utils()->GetX()); //x
        tetrahedralGradientConfig.Buffer(ipcSolver->TETRAS); // tetrahedra
        tetrahedralGradientConfig.Buffer(kTMP_GRADIENT);
        tetrahedralGradientConfig.Buffer(kNODE_IDX_BUFFER);
        tetrahedralGradientConfig.Uniform("numtets", (unsigned int)numtets);
        tetrahedralGradientConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
        tetrahedralGradientConfig.Uniform("volumestiffness", (double)stepSettings.volumeStiffness);
        tetrahedralGradientConfig.Uniform("volumebarrierepsilon", (double)stepSettings.volumebarrierepsilon);
        tetrahedralGradientConfig.Uniform("volumebarrierstiffness", (double)stepSettings.volumebarriersiffness);
        tetrahedralGradientConfig.Uniform("idxstart", (unsigned int)gradientTypes[3].offset);
        Dispatcher()->Dispatch("gradient_tetrahedral.comp", tetrahedralGradientConfig);
    }

    std::string RANGES = "gradientBuilderGpuGradientRanges";
    std::string PERMUTATION = "gradientBuilderGradientPermuation";
    int numRanges;
    
    ComputeUtilities::RangeContraction(
        kNODE_IDX_BUFFER, 
        RANGES, 
        PERMUTATION, 
        &numRanges, 
        Dispatcher());

    ComputeUtilities::ensureBuffer<dvec3>(GrabGradient(), numnodes, BufferManager());
    ContractGradients(GrabTempGradient(), PERMUTATION, RANGES, GrabGradient());


    LOG_DEBUG_THROTTLE(5000) << "[GradientBuilder::BuildGradients] numGradients=" << BufferManager()->NumElements(GrabTempGradient());

    endComputeDuration();

}

void GradientBuilder::CpuGradients(const SimulationSettings& stepSettings){
    
    startComputeDuration();
    
    int numElements = BufferManager()->NumElements(Utils()->GetX());

    std::vector<dvec3> currentPositions;
    std::vector<dvec3> initialPositions;
    std::vector<dvec3> currentVelocities;
    std::vector<double> masses;
    std::vector<spring> springs;
    std::vector<tetrahedron> tetras;
    std::vector<grabconstraint> grabs;

    BufferManager()->getData(ipcSolver->GetIpcUtils()->GetX(), currentPositions);
    BufferManager()->getData(ipcSolver->GetIpcUtils()->GetM(), masses);
    BufferManager()->getData(ipcSolver->POSITION, initialPositions);
    BufferManager()->getData(ipcSolver->VELOCITY, currentVelocities);
    BufferManager()->getData(ipcSolver->DISTANCE, springs);
    BufferManager()->getData(ipcSolver->TETRAS, tetras);
    BufferManager()->getData(ipcSolver->GRAB_CONSTRAINTS, grabs);

    // note: sets it to zero
    std::vector<dvec3> gradients(numElements, dvec3(0));



    if(SimulationSettings::doInerta){
        for(int i = 0; i < numElements; i++){
            dvec3 x = currentPositions[i];
            dvec3 x0 = initialPositions[i];
            dvec3 v0 = currentVelocities[i];
            double mass = masses[i];

            dvec3 inertaGradient = SharedMath::inerta_derivative(x, x0, v0, stepSettings.deltaTime, mass)
                * 1.0;

            gradients[i] += inertaGradient;
        }
    }

    if(SimulationSettings::doGravity){
        for(int i = 0; i < numElements; i++){
            dvec3 x = currentPositions[i];
            dvec3 x0 = initialPositions[i];
            dvec3 v0 = currentVelocities[i];
            double mass = masses[i];

            dvec3 gravityGradient = SharedMath::gravity_derivative(x, stepSettings.gravity, mass)
                * stepSettings.deltaTime * stepSettings.deltaTime;

            gradients[i] += gravityGradient;
        }
    }

    if(SimulationSettings::doGroundField){
        for(int i = 0; i < numElements; i++){
            dvec3 x = currentPositions[i];
            dvec3 x0 = initialPositions[i];
            dvec3 v0 = currentVelocities[i];
            double mass = masses[i];

            dvec3 groundDerivative = SharedMath::ground_field_derivative(x, stepSettings.groundHeight, stepSettings.groundStiffness)
                * stepSettings.deltaTime * stepSettings.deltaTime;

            gradients[i] += groundDerivative;
        }
    }

    if(SimulationSettings::doSprings){
        for(const auto& spring : springs){
            dvec3 s0 = currentPositions[spring.a];
            dvec3 s1 = currentPositions[spring.b];

            dvec3x2 springDerivative = SharedMath::spring_derivative(s0, s1, spring.dist, stepSettings.springStiffness);

            gradients[spring.a] += springDerivative.e0 * stepSettings.deltaTime * stepSettings.deltaTime;
            gradients[spring.b] += springDerivative.e1 * stepSettings.deltaTime * stepSettings.deltaTime;
        }
    }
    
    if(SimulationSettings::doVolume){
        for(const auto& tet : tetras){
            dvec3 v0 = currentPositions[tet.v0];
            dvec3 v1 = currentPositions[tet.v1];
            dvec3 v2 = currentPositions[tet.v2];
            dvec3 v3 = currentPositions[tet.v3];

            dvec3x4 volumeDerivative = SharedMath::volume_potential_derivative(v0, v1, v2, v3, tet.restVolume, stepSettings.volumeStiffness);
            dvec3x4 volumeBarrierDerivative = SharedMath::volume_barrier_potential_derivative(v0, v1, v2, v3, stepSettings.volumebarrierepsilon, stepSettings.volumebarriersiffness);

            gradients[tet.v0] += (volumeDerivative.e0 + volumeBarrierDerivative.e0) * stepSettings.deltaTime * stepSettings.deltaTime;
            gradients[tet.v1] += (volumeDerivative.e1 + volumeBarrierDerivative.e1) * stepSettings.deltaTime * stepSettings.deltaTime;
            gradients[tet.v2] += (volumeDerivative.e2 + volumeBarrierDerivative.e2) * stepSettings.deltaTime * stepSettings.deltaTime;
            gradients[tet.v3] += (volumeDerivative.e3 + volumeBarrierDerivative.e3) * stepSettings.deltaTime * stepSettings.deltaTime;
        }
        
    }

    if(grabs.size() > 0){
        for(const auto& grab : grabs){
            dvec3 currentPos = currentPositions[grab.targetIndex];

            dvec3 grabGradient = SharedMath::grab_potential_derivative(currentPos, grab.targetPos, stepSettings.grabstiffness)
                * stepSettings.deltaTime * stepSettings.deltaTime;

            gradients[grab.targetIndex] += grabGradient;

        }
    }

    ComputeUtilities::ensureBuffer<dvec3>(GrabGradient(), numElements, BufferManager());
    BufferManager()->setData(GrabGradient(), gradients);

    endComputeDuration();

}


// todo: important: bug: if some elements are deleted from the simulation, input buffers will report unchanged sizes, unless num elements explicitly track it in buffer manager
void GradientBuilder::ContractGradients(const std::string& SRC_GRADIENTS, std::string& ORDERING, std::string& RANGES, const std::string& DST_GRADIENTS){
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

void GradientBuilder::Negate(const std::string& GRADIENT, const std::string& DESCENT_BUFFER){
    int numElements = BufferManager()->NumElements(GRADIENT);

    ComputeUtilities::ensureBuffer<dvec3>(DESCENT_BUFFER, numElements, BufferManager());


    DispatchConfig negateConfig(numElements);
    negateConfig.Buffer(GRADIENT);
    negateConfig.Buffer(DESCENT_BUFFER);
    negateConfig.Uniform("numelements", (unsigned int)numElements);
    Dispatcher()->Dispatch("gradient_negate.comp", negateConfig);
}
