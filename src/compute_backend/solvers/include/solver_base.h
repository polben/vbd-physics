#pragma once


#include "compute_buffer_manager.h"
#include "simulation_container.h"
#include "simulation_settings.h"

class SolverBase{

public:

    SolverBase(SimulationContainer* simContainer);

    virtual void Integrate(SimulationSettings& stepSettings) = 0;

private:

    SimulationContainer* simContainer;
};