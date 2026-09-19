#pragma once


#include "double_math.h"
#include "ipc_utils.h"
#include "simulation_settings.h"
#include "solver_base.h"
#include "solver_module.h"


class PotentialBuilder : public IpcModule{
public:
    PotentialBuilder(IpcSolver* solver);

    double IncrementalPotential(const SimulationSettings& stepSettings);
    
    void InertalPotential(
        const std::string& x,
        const std::string& x0,
        const std::string& v0,
        const std::string& masses
    );

    void GravitationalPotential(
        const std::string& x,
        const dvec3& gravity
    );

public:
    const std::string& GetE(){
        return E;
    }
    
private:
    const std::string E = "potentialVector";
};