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
    void SpringGradient(double deltatime, double springStiffness);
    void GroundFieldGradient(double deltatime, double groundHeight, double groundStiffness);
    
    std::string GetPotentialGradient() { return POTENTIAL_GRADIENT; }
    std::string GetBarrierGradient() { return BARRIER_GRADIENT; }
    std::string GetIpcGradient() { return COMBINED_GRADIENT; }
private:
    const std::string POTENTIAL_GRADIENT = "potentialGradientBuffer";
    const std::string BARRIER_GRADIENT = "barrierGradientBuffer";
    const std::string COMBINED_GRADIENT = "combinedGradientBuffer";
    const std::string NODAL_LOCK = "nodeLockBufferGradientBuilder";
};