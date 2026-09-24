#pragma once


#include "simulation_settings.h"
#include "solver_module.h"

#include <string>


class SolverBase;

class GradientBuilder : public IpcModule{
public:
    GradientBuilder(IpcSolver* baseSolver);

    void BuildGradients(const SimulationSettings& stepSettings);

    void ResetGradient(int numElements);
    void CombineGradients(int numElements);

    void InertalGradient(double deltatime);
    void GravityGradient(double deltatime, dvec3 gravity);
    void SpringGradient(double deltatime);
    
    std::string GetPotentialGradient() { return POTENTIAL_GRADIENT; }
    std::string GetBarrierGradient() { return BARRIER_GRADIENT; }
    std::string GetCombinedGradient() { return COMBINED_GRADIENT; }
private:
    const std::string POTENTIAL_GRADIENT = "potentialGradientBuffer";
    const std::string BARRIER_GRADIENT = "potentialGradientBuffer";
    const std::string COMBINED_GRADIENT = "combinedGradientBuffer";
};