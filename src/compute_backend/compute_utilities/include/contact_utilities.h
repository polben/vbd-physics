#pragma once

#include "compute_dispatcher.h"
#include "simulation_settings.h"
#include <string>
class ContactUtility{

public:
    ContactUtility(ComputeDispatcher* dispatcher, double barrierEpsilon);


    void BoundaryGradient(const SimulationSettings& stepSettings, const std::string& X, const std::string& GRADIENT);
    void BoundaryAP(const SimulationSettings& stepSettings, const std::string& X, const std::string& P, const std::string& AP);
    void EdgeBarrierGradient(
        const SimulationSettings& stepSettings, 
        const std::string& X, 
        const std::string& EDGES,
        const std::string& GRADIENT);
    void EdgeBarrierAP(
        const SimulationSettings& stepSettings, 
        const std::string& X, 
        const std::string& EDGES,
        const std::string& P,
        const std::string& AP
    );

private:
    ComputeDispatcher* dispatcher;
    double barrierEpsilon;
    double barrierStiffness = 10000.0;

    const std::string LOCK_BUFFER = "contactLocks";
};