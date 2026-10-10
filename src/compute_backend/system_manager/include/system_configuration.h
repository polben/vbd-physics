#pragma once


#include "double_math.h"
#include "solver_base.h"
#include <vector>

class SystemConfiguration{
public:
    SystemConfiguration(const SolverBase* solver);



    const std::vector<spring>& GrabSprings() const { return springs; }
    const std::vector<dvec3>& GrabNodes() const { return nodes; }

private:
    std::vector<dvec3> nodes;
    std::vector<spring> springs;
};