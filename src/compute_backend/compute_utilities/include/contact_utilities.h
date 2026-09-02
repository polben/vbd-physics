#pragma once

#include "bvh_builder.h"
#include "compute_dispatcher.h"
#include "graphics_data.h"
#include "simulation_settings.h"
#include <string>
class ContactUtility{

public:
    ContactUtility(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder, double barrierEpsilon);


    void BoundaryGradient(const SimulationSettings& stepSettings, const std::string& X, const std::string& GRADIENT);
    void BoundaryAP(const SimulationSettings& stepSettings, const std::string& X, const std::string& P, const std::string& AP);
    void EdgeBarrierGradient(
        const SimulationSettings& stepSettings, 
        const std::string& X, 
        const std::string& EDGES,
        const std::string& GRADIENT, GraphicsData * graphics);
    void EdgeBarrierAP(
        const SimulationSettings& stepSettings, 
        const std::string& X, 
        const std::string& EDGES,
        const std::string& P,
        const std::string& AP
    );

    static inline double barrierStiffness = 1000000.0;

private:
    ComputeDispatcher* dispatcher;
    BvhBuilder* bvhBuilder;
    
    double barrierEpsilon;

    const std::string LOCK_BUFFER = "contactLocks";
};