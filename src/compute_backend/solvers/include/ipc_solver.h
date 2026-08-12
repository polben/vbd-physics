#pragma once

#include "compute_dispatcher.h"
#include "opengl_context.h"
#include "simulation_container.h"
#include "simulation_settings.h"
#include "solver_base.h"

#include <memory>
#include <string>
#include <vector>

#include <Eigen/SparseCholesky>


class IpcSolver : public SolverBase{

public:
        float springStiffness = 3000;
        float barrierWidth = 0.1;

public:
    IpcSolver(OpenglContext* computeContext);


    void Integrate(SimulationSettings& stepSettings) override;
    
    std::unique_ptr<ComputeDispatcher> dispatcher;

public:


    std::string POSITION_ITERATE = "positionIterate";
    std::string INERTA_PREDICTION = "inertaPrediction";
    std::string GRADIENT = "gradient";
    std::string MASSES = "masses";

    std::string DELTA_POSITION = "deltaPosition";
    std::string CG_RESIDUAL = "cgResidual";
    std::string CG_DIRECTION = "cgDirection";
    std::string CG_HESSIAN_AP = "cgHessianAp";
    std::string CLOSEST_DISTANCE = "closestDistance";

    std::string CLOSEST_POINTS = "closestPOints";
    std::string TOIs = "timeOfImpacts";

    std::string TRIAL_POSITIONS = "trialPositions";

    std::string PLACEHOLDER_FLOAT1 = "placeholderf1";
    std::string PLACEHOLDER_FLOAT3 = "placeholderf3";

private:

    void computeInertaGradient(std::string gradientBuffer, std::string inertialPrediction, std::string positionFixedPoint);
    bool integratePositions(SimulationSettings& stepSettings);
    std::vector<float3> newtonPositionUpdate(float safeStep, const std::vector<float3> gradients, std::vector<float3> positionIterate);
    void ConjugateGradientHessians(SimulationSettings& settings);
    void ApplyHessian(SimulationSettings& settings, std::string direction,std::string result);


    void enusreBufferSize();

};