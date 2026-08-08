#pragma once


#include "compute_dispatcher.h"
#include "simulation_container.h"
#include "simulation_settings.h"
#include "solver_base.h"

#include <memory>
#include <string>

class IpcSolver : public SolverBase{

public:
    IpcSolver(SimulationContainer* simContainer);


    void Integrate(SimulationSettings& stepSettings) override;

private:
    void ensureBufferSizes();
    void expandIfNeeded(std::string& bufferName, int maxValue);

private:

    SimulationContainer* simContainer;
    std::unique_ptr<ComputeDispatcher> dispatcher;

    void computeInertaGradient(std::string gradientBuffer, std::string inertialPrediction, std::string positionFixedPoint);

    

private:
    std::string SCRATCH1 = "scratch1";
    std::string SCRATCH2 = "scratch2";
    std::string SCRATCH3 = "scratch3";

    std::string INERTA_PREDICTION = "inertaPrediction";
    std::string GRADIENT = "gradient";
    std::string POSITION_ITERATE = "positionIterate";
  
};