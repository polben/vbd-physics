#pragma once

#include "solver_module.h"
#include <string>

class IpcSolver;

class TimeOfInversion : public IpcModule{
public:
    TimeOfInversion(IpcSolver* solver);

    double EarliestTimeOfInversion(const std::string& X, const std::string& V, const std::string& TETS);
    
};