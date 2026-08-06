#pragma once


#include "simulation_container.h"
#include "simulation_settings.h"
#include "solver_base.h"

class IpcSolver : public SolverBase{

public:
    IpcSolver(SimulationContainer* simContainer);


    void Integrate(SimulationSettings& stepSettings) override;

private:


    SimulationContainer* simContainer;
};