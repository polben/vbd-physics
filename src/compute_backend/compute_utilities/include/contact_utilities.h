#pragma once

#include "bvh_builder.h"
#include "compute_dispatcher.h"
#include "graphics_data.h"
#include "simulation_settings.h"
#include <string>
class ContactUtility{

public:
    ContactUtility(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder);


    void BoundaryGradient(const SimulationSettings& stepSettings, const std::string& X, const std::string& GRADIENT, double barrierStiffness, double barrierEpsilon);
    void BoundaryAP(const SimulationSettings& stepSettings, const std::string& X, const std::string& P, const std::string& AP, double barrierStiffness, double barrierEpsilon);
    void EdgeBarrierGradient(
        const SimulationSettings& stepSettings, 
        const std::string& X, 
        const std::string& EDGES,
        const std::string& GRADIENT, GraphicsData * graphics,
        double barrierStiffness, double barrierEpsilon
)   ;
    void EdgeBarrierAP(
        const SimulationSettings& stepSettings, 
        const std::string& X, 
        const std::string& EDGES,
        const std::string& P,
        const std::string& AP,
        double barrierStiffness, double barrierEpsilon
    );

    static double MinEdgeDistance(
        const std::string& POSITIONS,
        const std::string& EDGES,
        ComputeDispatcher* dispatcher
    );

    static double VertexWallMinDistance(
        const std::string& POSITIONS,
        const daabb& boundary,
        ComputeDispatcher* dispatcher
    );

    double CalculateK(
        const SimulationSettings& stepSettings, 
        const std::string& GRADIENT, 
        const std::string& BARRIER_GRADIENT,
        double characteristicLengh,
        double barrierEpsilon
    );

private:
    ComputeDispatcher* dispatcher;
    BvhBuilder* bvhBuilder;
    

    const std::string LOCK_BUFFER = "contactLocks";
};