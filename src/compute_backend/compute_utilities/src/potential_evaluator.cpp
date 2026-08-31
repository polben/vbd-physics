#include "potential_evaluator.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "scalars_math.h"
#include <vector>



PotentialEvaluator::PotentialEvaluator(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder, double barrierEpsilon){
    this->dispatcher = dispatcher;
    this->bvh = bvhBuilder;
    this->barrierEpsilon = barrierEpsilon;
}

double PotentialEvaluator::TotalPotentialEnergy(
    const std::string& POTENTIAL_ENERGY_OUT,
    const SimulationSettings& stepSettings,
    const double3& gravity,
    const double& springStiffness,
    const double& barrierStiffness,
    const double& barrierEpsilon,
    const std::string& INITIAL_POSITIONS,
    const std::string& POSITIONS,
    const std::string& VELOCITIES,
    const std::string& MASSES,
    const std::string& DISTANCE_CONSTRAINTS,
    const std::string& EDGES
){

    int numVertices = dispatcher->GetBufferManager()->NumElements(POSITIONS);
    int numDistanceConstraints = dispatcher->GetBufferManager()->NumElements(DISTANCE_CONSTRAINTS);
    int numEdges = dispatcher->GetBufferManager()->NumElements(EDGES);

    ComputeUtilities::ensureBuffer<double>(POTENTIAL_ENERGY_OUT, numVertices, dispatcher->GetBufferManager());
    ComputeUtilities::ensureBuffer<unsigned int>(ENERGY_LOCKS, numVertices, dispatcher->GetBufferManager());

    ResetPotentialEnergy(
        numVertices,
        POTENTIAL_ENERGY_OUT
    );

    InertalEnergy(
        POTENTIAL_ENERGY_OUT,
        numVertices,
        stepSettings,
        gravity,
        INITIAL_POSITIONS,
        POSITIONS,
        VELOCITIES,
        MASSES
    );

    ElasticEnergy(
        POTENTIAL_ENERGY_OUT,
        numDistanceConstraints,
        stepSettings,
        springStiffness,
        POSITIONS,
        DISTANCE_CONSTRAINTS
    );

    BoundaryBarrierEnergy(
        POTENTIAL_ENERGY_OUT,
        numVertices, 
        stepSettings, 
        barrierStiffness, 
        barrierEpsilon, 
        POSITIONS
    );


    /*EdgeBarrierEnergy(
        POTENTIAL_ENERGY_OUT,
        numEdges,
        stepSettings,
        barrierStiffness,
        barrierEpsilon,
        POSITIONS,
        EDGES
    );*/


    std::vector<double> potentials;
    dispatcher->GetBufferManager()->getData(POTENTIAL_ENERGY_OUT, potentials);

    double totalPotential = 0.0;
    for(int i = 0; i < potentials.size(); i++){
        totalPotential += potentials[i];
    }

    return totalPotential;
}

void PotentialEvaluator::PotentialGradient(
    const std::string& GRADIENT,
    const SimulationSettings& stepSettings,
    const double3& gravity,
    const double& springStiffness,
    const double& barrierStiffness,
    const double& barrierEpsilon,const std::string& INITIAL_POSITIONS,
    const std::string& POSITIONS,
    const std::string& VELOCITIES,
    const std::string& MASSES,
    const std::string& DISTANCE_CONSTRAINTS,
    const std::string& EDGES
){
    double epsilon = 0.00001;
    std::string DIFF_POS = "finiteDifferencePositions";

    unsigned int numGradients = dispatcher->GetBufferManager()->NumElements(GRADIENT);
    unsigned int numPositions = dispatcher->GetBufferManager()->NumElements(POSITIONS);

    ComputeUtilities::ensureBuffer<double3>(GRADIENT,numPositions,dispatcher->GetBufferManager());
    ComputeUtilities::ensureBuffer<double3>(DIFF_POS, numPositions, dispatcher->GetBufferManager());



    double baseEnergy = TotalPotentialEnergy(
            "basePotential",
        stepSettings,
        gravity,
        springStiffness, 
        barrierStiffness,
        barrierEpsilon,
        INITIAL_POSITIONS,
            POSITIONS,
        VELOCITIES,
        MASSES,
        DISTANCE_CONSTRAINTS,
        EDGES
    );
    
    
    std::vector<double3> gradients(numGradients);
    std::vector<double3> positions;
    dispatcher->GetBufferManager()->getData(POSITIONS, positions);
    std::vector<double3> modifiedPositions;

    modifiedPositions = positions;

    for(int i = 0; i < numPositions; i++){

        double3 p = positions[i];
        p.x += epsilon;
        modifiedPositions[i] = p;

        dispatcher->GetBufferManager()->setData(DIFF_POS, modifiedPositions);

        modifiedPositions[i] = positions[i];

        double potentialDx = TotalPotentialEnergy(
                "pE",
            stepSettings,
            gravity,
            springStiffness, 
            barrierStiffness,
            barrierEpsilon,
            INITIAL_POSITIONS,
                DIFF_POS,
            VELOCITIES,
            MASSES,
            DISTANCE_CONSTRAINTS,
            EDGES
        );

        p = positions[i];
        p.y += epsilon;
        modifiedPositions[i] = p;

        dispatcher->GetBufferManager()->setData(DIFF_POS, modifiedPositions);

        modifiedPositions[i] = positions[i];

        double potentialDy = TotalPotentialEnergy(
                "pE",
            stepSettings,
            gravity,
            springStiffness, 
            barrierStiffness,
            barrierEpsilon,
            INITIAL_POSITIONS,
                DIFF_POS,
            VELOCITIES,
            MASSES,
            DISTANCE_CONSTRAINTS,
            EDGES
        );

        p = positions[i];
        p.z += epsilon;
        modifiedPositions[i] = p;

        dispatcher->GetBufferManager()->setData(DIFF_POS, modifiedPositions);

        modifiedPositions[i] = positions[i];

        double potentialDz = TotalPotentialEnergy(
                "pE",
            stepSettings,
            gravity,
            springStiffness, 
            barrierStiffness,
            barrierEpsilon,
            INITIAL_POSITIONS,
                DIFF_POS,
            VELOCITIES,
            MASSES,
            DISTANCE_CONSTRAINTS,
            EDGES
        );


        double3 grad;
        grad.x = (potentialDx - baseEnergy) / epsilon;
        grad.y = (potentialDy - baseEnergy) / epsilon;
        grad.z = (potentialDz - baseEnergy) / epsilon;

        gradients[i] = grad;

    }
    

    dispatcher->GetBufferManager()->setData(GRADIENT, gradients);
    
}

        
void PotentialEvaluator::ResetPotentialEnergy(int numVertices, const std::string& PE){
    DispatchConfig resetConfig(numVertices);
    resetConfig.Buffer(PE);
    resetConfig.Buffer(ENERGY_LOCKS);

    resetConfig.Uniform("numVertices", numVertices);

    dispatcher->Dispatch("reset_potential.comp", resetConfig);
}

void PotentialEvaluator::InertalEnergy(
    const std::string& PE,
    int numVertices, 
    const SimulationSettings& stepSettings,
    const double3& gravity,
    const std::string& INITIAL_POSITIONS,
    const std::string& POSITIONS,
    const std::string& VELOCITIES,
    const std::string& MASSES
){
    DispatchConfig inertalPotentialConfig(numVertices);
    inertalPotentialConfig.Buffer(INITIAL_POSITIONS);
    inertalPotentialConfig.Buffer(POSITIONS);
    inertalPotentialConfig.Buffer(VELOCITIES);
    inertalPotentialConfig.Buffer(MASSES);
    inertalPotentialConfig.Buffer(PE);

    inertalPotentialConfig.Uniform("numVertices", (unsigned int)numVertices);
    inertalPotentialConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    inertalPotentialConfig.Uniform("gravity", (double3)gravity);

    dispatcher->Dispatch("inertal_potential.comp", inertalPotentialConfig);
}

void PotentialEvaluator::ElasticEnergy(
    const std::string& PE,
    int numDistanceConstraints,
    const SimulationSettings& stepSettings,
    const double& springStiffness,
    const std::string& POSITIONS,
    const std::string& DISTANCE_CONSTRAINTS
){
    DispatchConfig elasticEnergyConfig(numDistanceConstraints);
    elasticEnergyConfig.Buffer(POSITIONS);
    elasticEnergyConfig.Buffer(DISTANCE_CONSTRAINTS);
    elasticEnergyConfig.Buffer(PE);
    elasticEnergyConfig.Buffer(ENERGY_LOCKS);

    elasticEnergyConfig.Uniform("numDistances", (unsigned int)numDistanceConstraints);
    elasticEnergyConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    elasticEnergyConfig.Uniform("springStiffness", (double)springStiffness);

    dispatcher->Dispatch("elastic_potential.comp", elasticEnergyConfig);
}

void PotentialEvaluator::BoundaryBarrierEnergy(
    const std::string& PE,
    int numVertices,
    const SimulationSettings& stepSettings,
    const double& barrierStiffness,
    const double& barrierEpsilon,
    const std::string& POSITIONS
){
    DispatchConfig boundaryBarrierEnergyConfig(numVertices);
    boundaryBarrierEnergyConfig.Buffer(POSITIONS);
    boundaryBarrierEnergyConfig.Buffer(PE);

    boundaryBarrierEnergyConfig.Uniform("numVertices", (unsigned int)numVertices);
    boundaryBarrierEnergyConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    boundaryBarrierEnergyConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);
    boundaryBarrierEnergyConfig.Uniform("barrierStiffness", (double)barrierStiffness);
    boundaryBarrierEnergyConfig.Uniform("minBounds", (double3)stepSettings.bounds.min);
    boundaryBarrierEnergyConfig.Uniform("maxBounds", (double3)stepSettings.bounds.max);

    dispatcher->Dispatch("boundary_barrier_potential.comp", boundaryBarrierEnergyConfig);
}

void PotentialEvaluator::EdgeBarrierEnergy(
    const std::string& PE,
    int numEdges,
    const SimulationSettings& stepSettings,
    const double& barrierStiffness,
    const double& barrierEpsilon,
    const std::string& POSITIONS,
    const std::string& EDGES
){
    std::cout << "Edge barrier energy currently returns" << std::endl;

    return;

    DispatchConfig barrierEnergyConfig(numEdges);
    barrierEnergyConfig.Buffer(POSITIONS);
    barrierEnergyConfig.Buffer(EDGES);
    barrierEnergyConfig.Buffer(PE);
    barrierEnergyConfig.Buffer(ENERGY_LOCKS);

    barrierEnergyConfig.Uniform("numEdges", (unsigned int)numEdges);
    barrierEnergyConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    barrierEnergyConfig.Uniform("barrierStiffness", (double)barrierStiffness);
    barrierEnergyConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);

    dispatcher->Dispatch("barrier_potential.comp", barrierEnergyConfig);
}
