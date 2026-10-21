#include "potential_builder.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "ipc_potentials.h"
#include "ipc_utils.h"
#include "logging.h"
#include "simulation_settings.h"
#include "solver_module.h"

#include "ipc_solver.h"
#include <string>
#include <vector>

PotentialBuilder::PotentialBuilder(IpcSolver* solver) : IpcModule(solver){
    
}

double PotentialBuilder::FastGpuPotentials(
    const std::string& X,
    const SimulationSettings& stepSettings)
{
    // Count elements
    const unsigned int numnodes =
        BufferManager()->NumElements(X);

    const unsigned int numsprings =
        BufferManager()->NumElements(ipcSolver->DISTANCE);

    const unsigned int numtets =
        BufferManager()->NumElements(ipcSolver->TETRAS);

    
    // Describe potential terms
    struct potentialelement
    {
        unsigned int offset;
        unsigned int count;
    };

    potentialelement potentialElements[] = {
        {0, numnodes},        // 0: Nodal potentials (and grabs <= nodes)
        {0, numsprings},      // 1: Spring elements
        {0, numtets},         // 2: Volume elements
    };

    // Calculate exclusive prefix sums and total buffer size
    unsigned int total = 0;

    for (auto& p : potentialElements)
    {
        p.offset = total;
        total += p.count;
    }

    // Allocate shared potential buffer
    ComputeUtilities::ensureBuffer<double>(kTMP_POTENTIALS, total, BufferManager());

    const unsigned int numgrabs =
        BufferManager()->NumElements(ipcSolver->GrabConstraintsBuffer());

    if(numgrabs > numnodes){
        LOG_ERROR() << "Cannot grab more particles then there are particles";
        return 0.0;
    }

    DispatchConfig nodalPotentialConfig(numnodes);
    nodalPotentialConfig.Buffer(ipcSolver->POSITION);
    nodalPotentialConfig.Buffer(X);
    nodalPotentialConfig.Buffer(ipcSolver->GetIpcUtils()->GetM());
    nodalPotentialConfig.Buffer(ipcSolver->VELOCITY);
    nodalPotentialConfig.Buffer(ipcSolver->GrabConstraintsBuffer());
    nodalPotentialConfig.Buffer(kTMP_POTENTIALS);
    nodalPotentialConfig.Uniform("numnodes", numnodes);
    nodalPotentialConfig.Uniform("numgrabs", numgrabs);
    nodalPotentialConfig.Uniform("deltatime", stepSettings.deltaTime);
    nodalPotentialConfig.Uniform("gravity", (dvec3)stepSettings.gravity);
    nodalPotentialConfig.Uniform("groundheight", stepSettings.groundHeight);
    nodalPotentialConfig.Uniform("groundstiffness", stepSettings.groundStiffness);
    nodalPotentialConfig.Uniform("grabstiffness", stepSettings.grabstiffness);
    nodalPotentialConfig.Uniform("idxstart", potentialElements[0].offset);
    nodalPotentialConfig.Uniform("doinerta", (unsigned int)(SimulationSettings::doInerta ? 1 : 0));
    nodalPotentialConfig.Uniform("dogravity", (unsigned int)(SimulationSettings::doGravity ? 1 : 0));
    nodalPotentialConfig.Uniform("dogroundfield", (unsigned int)(SimulationSettings::doGroundField ? 1 : 0));
    nodalPotentialConfig.Uniform("dograbs", (unsigned int)(numgrabs > 0 ? 1 : 0));
    Dispatcher()->Dispatch("potential_nodes.comp", nodalPotentialConfig);
    
    DispatchConfig springPotentialConfig(numsprings);
    springPotentialConfig.Buffer(ipcSolver->DISTANCE); // springs
    springPotentialConfig.Buffer(X); //x
    springPotentialConfig.Buffer(kTMP_POTENTIALS); // potential
    springPotentialConfig.Uniform("numSprings", (unsigned int)numsprings);
    springPotentialConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    springPotentialConfig.Uniform("springStiffness", (double)stepSettings.springStiffness);
    springPotentialConfig.Uniform("idxstart", (unsigned int)potentialElements[1].offset);
    springPotentialConfig.Uniform("dosprings", (unsigned int)(SimulationSettings::doSprings ? 1 : 0));
    Dispatcher()->Dispatch("potential_spring.comp", springPotentialConfig);

    DispatchConfig tetrahedronPotentialConfig(numtets);
    tetrahedronPotentialConfig.Buffer(ipcSolver->TETRAS); // tetrahedra
    tetrahedronPotentialConfig.Buffer(X); //x
    tetrahedronPotentialConfig.Buffer(kTMP_POTENTIALS); // energies
    tetrahedronPotentialConfig.Uniform("numtets", (unsigned int)numtets);
    tetrahedronPotentialConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    tetrahedronPotentialConfig.Uniform("volumestiffness", (double)stepSettings.volumeStiffness);
    tetrahedronPotentialConfig.Uniform("volumebarrierepsilon", (double)stepSettings.volumebarrierepsilon);
    tetrahedronPotentialConfig.Uniform("volumebarrierstiffness", (double)stepSettings.volumebarriersiffness);
    tetrahedronPotentialConfig.Uniform("idxstart", (unsigned int)potentialElements[2].offset);
    tetrahedronPotentialConfig.Uniform("dovolume", (unsigned int)(SimulationSettings::doVolume ? 1 : 0));
    Dispatcher()->Dispatch("potential_tets.comp", tetrahedronPotentialConfig);


    // Sum all potential contributions
    return ComputeUtilities::SumDouble(
        kTMP_POTENTIALS, total, Dispatcher());
}


double PotentialBuilder::GpuPotentials(const std::string& X, const SimulationSettings& stepSettings){
    

    double Egpu = 0.0;

    if(SimulationSettings::doInerta){
        Egpu += InertalPotential(X, stepSettings.deltaTime);
    }

    if(SimulationSettings::doGravity){
        Egpu += GravityPotential(X, stepSettings.deltaTime, stepSettings.gravity);
    }

    if(SimulationSettings::doSprings){
        Egpu += SpringPotential(X, stepSettings.deltaTime, stepSettings.springStiffness);
    }

    if(SimulationSettings::doGroundField){
        Egpu += GroundFieldPotential(X, stepSettings.deltaTime, stepSettings.groundHeight, stepSettings.groundStiffness);
    }

    if(SimulationSettings::doVolume){
        if(BufferManager()->NumElements(ipcSolver->TETRAS) > 0){
            Egpu += VolumePotential(X, ipcSolver->TETRAS, stepSettings.deltaTime, stepSettings.volumeStiffness);
        }
        if(BufferManager()->NumElements(ipcSolver->TETRAS) > 0){
            Egpu += VolumeBarrierPotential(X, ipcSolver->TETRAS, stepSettings.deltaTime, stepSettings.volumebarrierepsilon, stepSettings.volumebarriersiffness);
        }
    }

    const std::string& kGRAB_CONSTRAINTS = ipcSolver->GrabConstraintsBuffer();
    int numGrabConstraints = BufferManager()->NumElements(kGRAB_CONSTRAINTS);

    if(numGrabConstraints > 0){
        Egpu += GrabPotential(X, kGRAB_CONSTRAINTS, stepSettings.deltaTime, stepSettings.grabstiffness);
    }
    
    // todo: barrier potentials

    return Egpu;
}

double PotentialBuilder::CpuPotentials(const std::string& X, const SimulationSettings& stepSettings){
    int numNodes = BufferManager()->NumElements(X);

    double Etotal = 0.0;

    std::vector<dvec3> initPositions;
    std::vector<dvec3> currentPositions;
    std::vector<double> masses;
    std::vector<dvec3> currentVelocities;
    std::vector<grabconstraint> grabs;

    BufferManager()->getData(X, currentPositions);
    BufferManager()->getData(ipcSolver->POSITION, initPositions);
    BufferManager()->getData(Utils()->GetM(), masses);
    BufferManager()->getData(ipcSolver->VELOCITY, currentVelocities);
    BufferManager()->getData(ipcSolver->GRAB_CONSTRAINTS, grabs);

    if(SimulationSettings::doInerta){
        for(int i = 0; i < numNodes; i++){
            dvec3 x0 = initPositions[i];
            dvec3 x = currentPositions[i];
            dvec3 v = currentVelocities[i];
            double mass = masses[i];

            // no dt multiplier, inerta term
            double Einerta = SharedMath::inerta_potential(x, x0, v, stepSettings.deltaTime, mass)
                * 1.0;

            Etotal += Einerta;
        }
    }

    if(SimulationSettings::doGravity){
        for(int i = 0; i < numNodes; i++){
            dvec3 x0 = initPositions[i];
            dvec3 x = currentPositions[i];
            dvec3 v = currentVelocities[i];
            double mass = masses[i];

            // no dt multiplier, inerta term
            double Egravity = SharedMath::gravity_potential(x, stepSettings.gravity, mass) 
                * stepSettings.deltaTime * stepSettings.deltaTime;

            Etotal += Egravity;
        }
    }

    if(SimulationSettings::doGroundField){
        for(int i = 0; i < numNodes; i++){
            dvec3 x0 = initPositions[i];
            dvec3 x = currentPositions[i];
            dvec3 v = currentVelocities[i];
            double mass = masses[i];

            // no dt multiplier, inerta term
            double Eground = SharedMath::ground_field(x, stepSettings.groundHeight, stepSettings.groundStiffness) 
                * stepSettings.deltaTime * stepSettings.deltaTime;

            Etotal += Eground;
        }
    }


    if(SimulationSettings::doSprings){
        std::vector<spring> springs;
        BufferManager()->getData(ipcSolver->DISTANCE, springs);

        for(const auto& spr : springs) {
            dvec3 s0 = currentPositions[spr.a];
            dvec3 s1 = currentPositions[spr.b];

            double Espring = SharedMath::spring_potential(s0, s1, spr.dist, stepSettings.springStiffness) 
                * stepSettings.deltaTime * stepSettings.deltaTime;

            Etotal += Espring;
        }
    }


    if(SimulationSettings::doVolume){
        std::vector<tetrahedron> tetras;
        BufferManager()->getData(ipcSolver->TETRAS, tetras);

        for(int i = 0; i < tetras.size(); i++){
            const auto& tet = tetras[i];

            dvec3 v0 = currentPositions[tet.v0];
            dvec3 v1 = currentPositions[tet.v1];
            dvec3 v2 = currentPositions[tet.v2];
            dvec3 v3 = currentPositions[tet.v3];

            double Evolume = SharedMath::volume_potential(v0, v1, v2, v3, tet.restVolume, stepSettings.volumeStiffness)
                * stepSettings.deltaTime * stepSettings.deltaTime;

            double Evolume_barrier = SharedMath::volume_barrier_potential(v0, v1, v2, v3, stepSettings.volumebarrierepsilon, stepSettings.volumebarriersiffness)
                * stepSettings.deltaTime * stepSettings.deltaTime;

            Etotal += (Evolume + Evolume_barrier);
        }
    }

    if(grabs.size() > 0){
        for(int i = 0; i < grabs.size(); i++){
            const auto& gc = grabs[i];

            dvec3 target = gc.targetPos;
            dvec3 currentPos = currentPositions[gc.targetIndex];


            double Egrab = SharedMath::grab_potential(currentPos, target, stepSettings.grabstiffness)
                * stepSettings.deltaTime * stepSettings.deltaTime;

            Etotal += Egrab;
        }
    }
    
    return Etotal;
}

double PotentialBuilder::InertalPotential(const std::string& X, double deltatime){
    const auto& M = ipcSolver->GetIpcUtils()->GetM();

    int numNodes = BufferManager()->NumElements(X);

    int xSize = BufferManager()->NumElements(X);
    int mSize = BufferManager()->NumElements(M);
    int velocitySize = BufferManager()->NumElements(ipcSolver->VELOCITY);

    if (xSize != numNodes ||
        mSize != numNodes ||
        velocitySize != numNodes
    ) {
        std::cerr << "PotentialBuilder::InertaPotential invalid arguments" << std::endl;
    }


    ComputeUtilities::ensureBuffer<double>(kTMP_POTENTIALS, numNodes, BufferManager());
    
    DispatchConfig inertalPotentialConfig(numNodes);
    inertalPotentialConfig.Buffer(ipcSolver->POSITION);
    inertalPotentialConfig.Buffer(X);
    inertalPotentialConfig.Buffer(M);
    inertalPotentialConfig.Buffer(ipcSolver->VELOCITY);
    inertalPotentialConfig.Buffer(kTMP_POTENTIALS);
    inertalPotentialConfig.Uniform("numElements", (unsigned int)numNodes);
    inertalPotentialConfig.Uniform("deltatime", (double)deltatime);
    inertalPotentialConfig.Uniform("idxstart", (unsigned int)0);
    Dispatcher()->Dispatch("potential_inerta.comp", inertalPotentialConfig);

    double Einerta = ComputeUtilities::SumDouble(kTMP_POTENTIALS, numNodes, Dispatcher());

    return Einerta;

}

double PotentialBuilder::GravityPotential(const std::string& X, double deltatime, dvec3 gravity){
    const auto& M = ipcSolver->GetIpcUtils()->GetM();

    int numNodes = BufferManager()->NumElements(X);

    int xSize = BufferManager()->NumElements(X);
    int mSize = BufferManager()->NumElements(M);

    if (xSize != numNodes ||
        mSize != numNodes
    ) {
        std::cerr << "PotentialBuilder::GravityPotential invalid arguments" << std::endl;
    }


    ComputeUtilities::ensureBuffer<double>(kTMP_POTENTIALS, numNodes, BufferManager());
    
    DispatchConfig gravityPotentialConfig(numNodes);
    gravityPotentialConfig.Buffer(X);
    gravityPotentialConfig.Buffer(M);
    gravityPotentialConfig.Buffer(kTMP_POTENTIALS);
    gravityPotentialConfig.Uniform("numElements", (unsigned int)numNodes);
    gravityPotentialConfig.Uniform("deltatime", (double)deltatime);
    gravityPotentialConfig.Uniform("gravity", (dvec3)gravity);
    gravityPotentialConfig.Uniform("idxstart", (unsigned int)0);
    Dispatcher()->Dispatch("potential_gravity.comp", gravityPotentialConfig);

    double Egravity = ComputeUtilities::SumDouble(kTMP_POTENTIALS, numNodes, Dispatcher());

    return Egravity;
}

double PotentialBuilder::SpringPotential(const std::string& X, double deltatime, double springStiffness){
    int numSprings = ipcSolver->BufferManager()->NumElements(ipcSolver->DISTANCE);

    ComputeUtilities::ensureBuffer<double>(kTMP_POTENTIALS, numSprings, BufferManager());

    DispatchConfig springPotentialConfig(numSprings);
    springPotentialConfig.Buffer(ipcSolver->DISTANCE); // springs
    springPotentialConfig.Buffer(X); //x
    springPotentialConfig.Buffer(kTMP_POTENTIALS); // potential
    springPotentialConfig.Uniform("numSprings", (unsigned int)numSprings);
    springPotentialConfig.Uniform("deltatime", (double)deltatime);
    springPotentialConfig.Uniform("springStiffness", (double)springStiffness);
    springPotentialConfig.Uniform("idxstart", (unsigned int)0);
    springPotentialConfig.Uniform("dosprings", (unsigned int)(SimulationSettings::doSprings ? 1 : 0));
    Dispatcher()->Dispatch("potential_spring.comp", springPotentialConfig);

    double Espring = ComputeUtilities::SumDouble(kTMP_POTENTIALS, numSprings, Dispatcher());

    return Espring;
}

double PotentialBuilder::GroundFieldPotential(const std::string& X, double deltatime, double groundHeight, double groundStiffness){
    int numNodes = ipcSolver->BufferManager()->NumElements(X);

    ComputeUtilities::ensureBuffer<double>(kTMP_POTENTIALS, numNodes, BufferManager());
    
    DispatchConfig groundFieldPotential(numNodes);
    groundFieldPotential.Buffer(X); //x
    groundFieldPotential.Buffer(kTMP_POTENTIALS); //potential
    groundFieldPotential.Uniform("numElements", (unsigned int)numNodes);
    groundFieldPotential.Uniform("deltatime", (double)deltatime);
    groundFieldPotential.Uniform("groundStiffness", (double)groundStiffness);
    groundFieldPotential.Uniform("groundHeight", (double)groundHeight);
    groundFieldPotential.Uniform("idxstart", (unsigned int)0);
    Dispatcher()->Dispatch("potential_ground_field.comp", groundFieldPotential);

    double Egroundfield = ComputeUtilities::SumDouble(kTMP_POTENTIALS, numNodes, Dispatcher());

    return Egroundfield;
}


double PotentialBuilder::VolumePotential(const std::string& X, const std::string& TETS, double deltatime, double volumeStiffness){
    int numTets = ipcSolver->BufferManager()->NumElements(TETS);

    ComputeUtilities::ensureBuffer<double>(kTMP_POTENTIALS, numTets, BufferManager());
    
    DispatchConfig volumePotentialConfig(numTets);
    volumePotentialConfig.Buffer(TETS); // tetrahedra
    volumePotentialConfig.Buffer(X); //x
    // todo: improtant: note: i can comment out the E_VOLUME here, and i get no warning or error initially
    volumePotentialConfig.Buffer(kTMP_POTENTIALS); // energies
    volumePotentialConfig.Uniform("numTets", (unsigned int)numTets);
    volumePotentialConfig.Uniform("deltatime", (double)deltatime);
    volumePotentialConfig.Uniform("volumeStiffness", (double)volumeStiffness);
    volumePotentialConfig.Uniform("idxstart", (unsigned int)0);
    Dispatcher()->Dispatch("potential_volume.comp", volumePotentialConfig);

    double Evolume = ComputeUtilities::SumDouble(kTMP_POTENTIALS, numTets, Dispatcher());

    return Evolume;
}

double PotentialBuilder::VolumeBarrierPotential(const std::string& X, const std::string& TETS, double deltatime, double volumebarrierepsilon, double volumebarrierstiffness){
    int numTets = ipcSolver->BufferManager()->NumElements(TETS);

    ComputeUtilities::ensureBuffer<double>(kTMP_POTENTIALS, numTets, BufferManager());
    
    DispatchConfig volumePotentialConfig(numTets);
    volumePotentialConfig.Buffer(TETS); // tetrahedra
    volumePotentialConfig.Buffer(X); //x
    // todo: improtant: note: i can comment out the E_VOLUME_BARRIER here, and i get no warning or error initially
    volumePotentialConfig.Buffer(kTMP_POTENTIALS); // energies
    volumePotentialConfig.Uniform("numTets", (unsigned int)numTets);
    volumePotentialConfig.Uniform("deltatime", (double)deltatime);
    volumePotentialConfig.Uniform("volumebarrierepsilon", (double)volumebarrierepsilon);
    volumePotentialConfig.Uniform("volumebarrierstiffness", (double)volumebarrierstiffness);
    volumePotentialConfig.Uniform("idxstart", (unsigned int)0);
    Dispatcher()->Dispatch("potential_volume_barrier.comp", volumePotentialConfig);

    double Evolume_barrier = ComputeUtilities::SumDouble(kTMP_POTENTIALS, numTets, Dispatcher());

    return Evolume_barrier;
}

double PotentialBuilder::GrabPotential(const std::string& X, const std::string& GRAB_CONSTRAINTS, double deltatime, double grabstiffness){
    int numgrabs = BufferManager()->NumElements(GRAB_CONSTRAINTS);

    if(numgrabs <= 0){
        LOG_ERROR() << "[PotentialBuilder::GrabPotential] No grab constraints in grab buffer";
        return 0.0;
    }
    
    ComputeUtilities::ensureBuffer<double>(kTMP_POTENTIALS, numgrabs, BufferManager());
    
    DispatchConfig grabPotentialConfig(numgrabs);
    grabPotentialConfig.Buffer(X);
    grabPotentialConfig.Buffer(GRAB_CONSTRAINTS);
    grabPotentialConfig.Buffer(kTMP_POTENTIALS);
    grabPotentialConfig.Uniform("numgrabs", (unsigned int)numgrabs);
    grabPotentialConfig.Uniform("deltatime", (double)deltatime);
    grabPotentialConfig.Uniform("grabstiffness", (double)grabstiffness);
    grabPotentialConfig.Uniform("idxstart", (unsigned int)0);
    Dispatcher()->Dispatch("potential_grab.comp", grabPotentialConfig);

    double Egrab = ComputeUtilities::SumDouble(kTMP_POTENTIALS, numgrabs, Dispatcher());

    return Egrab;

}