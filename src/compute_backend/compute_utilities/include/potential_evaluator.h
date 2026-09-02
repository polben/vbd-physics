#pragma once


#include "bvh_builder.h"
#include "compute_dispatcher.h"
#include "simulation_settings.h"

class PotentialEvaluator{

public:
    double epsilon = 1e-4;

    PotentialEvaluator(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder, double barrierEpsilon);

    double TotalPotentialEnergy(    
        const std::string& POTENTIAL_ENERGY_OUT,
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
    );

    double PotentialGradient(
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
    );


    void HessianVectorProduct(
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
    );

private:
    void ResetPotentialEnergy(int numVertices, const std::string& PE);

    void InertalEnergy(
        const std::string& PE,
        int numVertices, 
        const SimulationSettings& stepSettings,
        const double3& gravity,
        const std::string& INITIAL_POSITIONS,
        const std::string& POSITIONS,
        const std::string& VELOCITIES,
        const std::string& MASSES
    );

    void ElasticEnergy(
        const std::string& PE,
        int numDistanceConstraints,
        const SimulationSettings& stepSettings,
        const double& springStiffness,
        const std::string& POSITIONS,
        const std::string& DISTANCE_CONSTRAINTS
    );

    void BoundaryBarrierEnergy(
        const std::string& PE,
        int numVertices,
        const SimulationSettings& stepSettings,
        const double& barrierStiffness,
        const double& barrierEpsilon,
        const std::string& POSITIONS
    );

    void EdgeBarrierEnergy(
        const std::string& PE,
        int numEdges,
        const SimulationSettings& stepSettings,
        const double& barrierStiffness,
        const double& barrierEpsilon,
        const std::string& POSITIONS,
        const std::string& EDGES
    );

private:
    

    std::string ENERGY_LOCKS = "energyLocks";

private:
    ComputeDispatcher* dispatcher;
    BvhBuilder* bvh;
    double barrierEpsilon;


};