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
    
    int NumElements(){
        return simContainer->GetPositions().size();
    }

    int NumEdges(){
        return simContainer->GetEdges().size();
    }

    std::unique_ptr<ComputeDispatcher> dispatcher;

public:

    std::string POSITION_BUFFER = "position";
    std::string VELOCITY_BUFFER = "velocity";
    std::string EDGES = "edges";
    std::string INFOS = "infos";

    std::string POSITION_ITERATE = "positionIterate";
    std::string INERTA_PREDICTION = "inertaPrediction";
    std::string GRADIENT = "gradient";
    std::string MASSES = "masses";

    std::string DISTANCES = "distances";
    std::string CLOSEST_POINTS = "closestPOints";
    std::string TOIs = "timeOfImpacts";

    std::string TRIAL_POSITIONS = "trialPositions";

    std::string PLACEHOLDER1 = "placeholder1";


private:

    SimulationContainer* simContainer;

    void computeInertaGradient(std::string gradientBuffer, std::string inertialPrediction, std::string positionFixedPoint);
    bool integratePositions(SimulationSettings& stepSettings);

    void CpuToGpu();
    void GpuToCpu();

};