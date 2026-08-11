#pragma once


#include "Eigen/Core"
#include "Eigen/SparseCore"
#include "compute_dispatcher.h"
#include "simulation_container.h"
#include "simulation_settings.h"
#include "solver_base.h"

#include <memory>
#include <string>
#include <vector>

#include <Eigen/SparseCholesky>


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

    std::string DELTA_POSITION = "deltaPosition";
    std::string CG_RESIDUAL = "cgResidual";
    std::string CG_DIRECTION = "cgDirection";
    std::string CG_HESSIAN_AP = "cgHessianAp";


    std::string DISTANCES = "distances";
    std::string CLOSEST_POINTS = "closestPOints";
    std::string TOIs = "timeOfImpacts";

    std::string TRIAL_POSITIONS = "trialPositions";

    std::string PLACEHOLDER_FLOAT1 = "placeholderf1";
    std::string PLACEHOLDER_FLOAT3 = "placeholderf3";

private:    
    std::vector<float3> cpuGradiets;
    std::vector<float3> cpuPositionUpdate;
    std::vector<float3> cpuPositionIterate;

    Eigen::VectorXf cpuEigenPositionIterate;
    Eigen::VectorXf cpuEigenTrial;
    Eigen::VectorXf cpuEigenGradients;

    Eigen::SparseMatrix<float> hessian;

    Eigen::SimplicialLDLT<
        Eigen::SparseMatrix<float>> solver;

    void cpuHessian(SimulationSettings& stepSettings);


private:

    SimulationContainer* simContainer;

    void computeInertaGradient(std::string gradientBuffer, std::string inertialPrediction, std::string positionFixedPoint);
    bool integratePositions(SimulationSettings& stepSettings);
    std::vector<float3> newtonPositionUpdate(float safeStep, const std::vector<float3> gradients, std::vector<float3> positionIterate);
    void ConjugateGradientHessians(SimulationSettings& settings);
    void ApplyHessian(SimulationSettings& settings, std::string direction,std::string result);


    void CpuToGpu();
    void GpuToCpu();

};