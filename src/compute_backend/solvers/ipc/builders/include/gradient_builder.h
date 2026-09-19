#pragma once


#include "solver_base.h"
#include "solver_module.h"

#include <string>


class SolverBase;

class GradientBuilder : public IpcModule{
public:
    GradientBuilder(IpcSolver* baseSolver);

    void InertalGradient();
    
private:
    const std::string POTENTIAL_GRADIENT = "potentialGradientBuffer";
    const std::string BARRIER_GRADIENT = "potentialGradientBuffer";
};