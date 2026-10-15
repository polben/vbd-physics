#pragma once


#include "double_math.h"
#include "ipc_utils.h"
#include "simulation_settings.h"
#include "solver_base.h"
#include "solver_module.h"


class PotentialBuilder : public IpcModule{
public:
    PotentialBuilder(IpcSolver* solver);

    // so we can mock in gmock
    virtual ~PotentialBuilder() = default;

    void ResetPotential(int numNodes);
    virtual double BuildPotentials(const std::string& X, const SimulationSettings& stepSettings);
    void CombinePotentials(int numNodes);

    void InertalPotential(const std::string& X, double deltatime);
    void GravityPotential(const std::string& X, double deltatime, dvec3 gravity);
    void SpringPotential(const std::string& X, double deltatime, double springStiffness);
    void VolumePotential(const std::string& X, const std::string& TETS, double deltatime, double volumeStiffness);
    void GroundFieldPotential(const std::string& X, double deltatime, double groundHeight, double groundStiffness);

public:
    const std::string& GetPotentialEnergyBuffer(){
        return E_POTENTIAL;
    }

    const std::string& GetBarrierEnergyBuffer(){
        return E_BARRIER;
    }

    const std::string& GetCombinedEnergyBuffer(){
        return E_COMBINED;
    }

private:
    const std::string E_POTENTIAL = "potentialBuilderPotentialEnergy";
    const std::string E_BARRIER = "potentialBuilderBarrierEnergy";
    const std::string E_COMBINED = "potentialBuilderCombinedEnergy";

};