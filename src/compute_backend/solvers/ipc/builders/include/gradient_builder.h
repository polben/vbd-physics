#pragma once


#include "solver_base.h"
#include "solver_module.h"

#include <string>


class SolverBase;

class GradientBuilder : public IpcModule{
public:
    GradientBuilder(IpcSolver* baseSolver);

    void ResetGradient(int numElements);
    void InertalGradient(double deltatime);
    void GravityGradient(double deltatime, dvec3 gravity);
    
    std::string GetPotentialGradient() { return POTENTIAL_GRADIENT; }
    std::string GetBarrierGradient() { return BARRIER_GRADIENT; }
private:
    const std::string POTENTIAL_GRADIENT = "potentialGradientBuffer";
    const std::string BARRIER_GRADIENT = "potentialGradientBuffer";
};