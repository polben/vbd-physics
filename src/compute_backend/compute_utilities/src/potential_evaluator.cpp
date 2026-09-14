#include "potential_evaluator.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "double_math.h"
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

    // todo: review energy terms and line search
    BoundaryBarrierEnergy(
        POTENTIAL_ENERGY_OUT,
        numVertices, 
        stepSettings, 
        barrierStiffness, 
        barrierEpsilon, 
        POSITIONS
    );


    
    EdgeBarrierEnergy(
        POTENTIAL_ENERGY_OUT,
        numEdges,
        stepSettings,
        barrierStiffness,
        barrierEpsilon,
        POSITIONS,
        EDGES
    );


    std::vector<double> potentials;
    dispatcher->GetBufferManager()->getData(POTENTIAL_ENERGY_OUT, potentials);

    double totalPotential = 0.0;
    for(int i = 0; i < potentials.size(); i++){
        totalPotential += potentials[i];
    }

    return totalPotential;
}

double PotentialEvaluator::PotentialGradient(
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
    std::string DIFF_POS = "finiteDifferencePositions";
    std::string DEBUG_ENERGY = "energyDebug";

    unsigned int numVertices = dispatcher->GetBufferManager()->NumElements(GRADIENT);
    unsigned int numDistances = dispatcher->GetBufferManager()->NumElements(DISTANCE_CONSTRAINTS);
    unsigned int numEdges = dispatcher->GetBufferManager()->NumElements(EDGES);

    ComputeUtilities::ensureBuffer<double3>(GRADIENT, numVertices,dispatcher->GetBufferManager());
    ComputeUtilities::ensureBuffer<double>(DEBUG_ENERGY, numVertices,dispatcher->GetBufferManager());

    // calculate 1 gradient per 1 vertex

    // inertal + gravity energies finite differenced
    DispatchConfig initGradientConfig(numVertices);
    initGradientConfig.Buffer(INITIAL_POSITIONS);
    initGradientConfig.Buffer(VELOCITIES);
    initGradientConfig.Buffer(POSITIONS);
    initGradientConfig.Buffer(MASSES);
    initGradientConfig.Buffer(GRADIENT);
    initGradientConfig.Buffer(DEBUG_ENERGY);

    initGradientConfig.Uniform("numVertices", (unsigned int)numVertices);
    initGradientConfig.Uniform("epsilon", (double)epsilon);
    initGradientConfig.Uniform("gravity", (double3)gravity);
    initGradientConfig.Uniform("deltatime", (double)stepSettings.deltaTime);

    dispatcher->Dispatch("inerta_gravity_fd.comp", initGradientConfig);



    // spring finite diff
    DispatchConfig springGradientConfig(numVertices);
    springGradientConfig.Buffer(POSITIONS);
    springGradientConfig.Buffer(DISTANCE_CONSTRAINTS);
    springGradientConfig.Buffer(GRADIENT);
    springGradientConfig.Buffer(DEBUG_ENERGY);

    springGradientConfig.Uniform("numVertices", (unsigned int)numVertices);
    springGradientConfig.Uniform("numDistances", (unsigned int)numDistances);
    springGradientConfig.Uniform("epsilon", (double)epsilon);
    springGradientConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    springGradientConfig.Uniform("springStiffness", (double)springStiffness);

    dispatcher->Dispatch("spring_fd.comp", springGradientConfig);



    // boundary barrier finite diff
    DispatchConfig boundaryBarrierGradientConfig(numVertices);
    boundaryBarrierGradientConfig.Buffer(POSITIONS);
    boundaryBarrierGradientConfig.Buffer(GRADIENT);
    boundaryBarrierGradientConfig.Buffer(DEBUG_ENERGY);

    boundaryBarrierGradientConfig.Uniform("numVertices", (unsigned int)numVertices);
    boundaryBarrierGradientConfig.Uniform("epsilon", (double)epsilon);
    boundaryBarrierGradientConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    boundaryBarrierGradientConfig.Uniform("barrierStiffness", (double)barrierStiffness);
    boundaryBarrierGradientConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);
    boundaryBarrierGradientConfig.Uniform("minBounds", (double3)stepSettings.bounds.min);
    boundaryBarrierGradientConfig.Uniform("maxBounds", (double3)stepSettings.bounds.max);

    dispatcher->Dispatch("boundary_barrier_fd.comp", boundaryBarrierGradientConfig);
    

    std::vector<double> debugEnergies;
    dispatcher->GetBufferManager()->getData(DEBUG_ENERGY, debugEnergies);

    double totalEnergy = 0.0;
    for(int i = 0; i < debugEnergies.size(); i++){
        totalEnergy += debugEnergies[i];
    }

    return totalEnergy;
}

void PotentialEvaluator::HessianVectorProduct(
    const std::string& AP,
    const std::string& P,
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
    unsigned int numVertices = dispatcher->GetBufferManager()->NumElements(POSITIONS);

    const std::string GRAD_TMP_1 = "tempHVPGradient1";
    const std::string GRAD_TMP_2 = "tempHVPGradient2";

    ComputeUtilities::ensureBuffer<double3>(GRAD_TMP_1, numVertices, dispatcher->GetBufferManager());
    ComputeUtilities::ensureBuffer<double3>(GRAD_TMP_2, numVertices, dispatcher->GetBufferManager());

    const std::string POS_TMP = "tempHVPPosition1";

    ComputeUtilities::ensureBuffer<double3>(POS_TMP, numVertices, dispatcher->GetBufferManager());

    DispatchConfig vectorNudgePositionConfigAddP(numVertices);
    vectorNudgePositionConfigAddP.Buffer(POSITIONS);
    vectorNudgePositionConfigAddP.Buffer(POS_TMP);
    vectorNudgePositionConfigAddP.Buffer(P);
    vectorNudgePositionConfigAddP.Uniform("numVertices", (unsigned int)numVertices);
    vectorNudgePositionConfigAddP.Uniform("signedEpsilon", (double)epsilon);
    dispatcher->Dispatch("vector_nudge_positions.comp", vectorNudgePositionConfigAddP);

    PotentialGradient(
        GRAD_TMP_1, 
        stepSettings, 
        gravity, 
        springStiffness, 
        barrierStiffness, 
        barrierEpsilon, 
        INITIAL_POSITIONS, 
        POS_TMP, 
        VELOCITIES, 
        MASSES, 
        DISTANCE_CONSTRAINTS, 
        EDGES
    );

    DispatchConfig vectorNudgePositionConfigSubP(numVertices);
    vectorNudgePositionConfigSubP.Buffer(POSITIONS);
    vectorNudgePositionConfigSubP.Buffer(POS_TMP);
    vectorNudgePositionConfigSubP.Buffer(P);
    vectorNudgePositionConfigSubP.Uniform("numVertices", (unsigned int)numVertices);
    vectorNudgePositionConfigSubP.Uniform("signedEpsilon", (double)-epsilon);
    dispatcher->Dispatch("vector_nudge_positions.comp", vectorNudgePositionConfigSubP);

    PotentialGradient(
        GRAD_TMP_2, 
        stepSettings, 
        gravity, 
        springStiffness, 
        barrierStiffness, 
        barrierEpsilon, 
        INITIAL_POSITIONS, 
        POS_TMP, 
        VELOCITIES, 
        MASSES, 
        DISTANCE_CONSTRAINTS, 
        EDGES
    );

    DispatchConfig centralDiffGradientConfig(numVertices);
    centralDiffGradientConfig.Buffer(GRAD_TMP_1);
    centralDiffGradientConfig.Buffer(GRAD_TMP_2);
    centralDiffGradientConfig.Buffer(P);
    centralDiffGradientConfig.Buffer(AP);
    centralDiffGradientConfig.Uniform("numVertices", (unsigned int)numVertices);
    centralDiffGradientConfig.Uniform("epsilon", (double)epsilon);
    //centralDiffGradientConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    dispatcher->Dispatch("central_diff_gradients.comp", centralDiffGradientConfig);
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

    dispatcher->Dispatch("wall_barrier_potential.comp", boundaryBarrierEnergyConfig);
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
    DispatchConfig barrierEnergyConfig(numEdges);
    barrierEnergyConfig.Buffer(POSITIONS);
    barrierEnergyConfig.Buffer(EDGES);
    barrierEnergyConfig.Buffer(PE);
    barrierEnergyConfig.Buffer(ENERGY_LOCKS);
    barrierEnergyConfig.Buffer(bvh->GetEdgeTreeNodes());
    barrierEnergyConfig.Buffer(bvh->GetEdgeTreeDABs());
    

    barrierEnergyConfig.Uniform("numEdges", (unsigned int)numEdges);
    barrierEnergyConfig.Uniform("deltatime", (double)stepSettings.deltaTime);
    barrierEnergyConfig.Uniform("barrierStiffness", (double)barrierStiffness);
    barrierEnergyConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);

    dispatcher->Dispatch("edge_barrier_potential.comp", barrierEnergyConfig);
}
