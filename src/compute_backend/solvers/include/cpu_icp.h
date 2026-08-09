#pragma once

#include "simulation_container.h"
#include "simulation_settings.h"
#include "solver_base.h"

#include <Eigen/Core>

class CpuICP : public SolverBase{

public:
    CpuICP(SimulationContainer* simContainer);

    void Integrate(SimulationSettings& stepSettings) override;

private:
    void ensureBufferSizes(int numPositions);

    void inertalGradient();
    void gravityGradient(float deltaTime);
    void barrierGradient(const SimulationSettings& stepSettings);

    float vertexTimeOfImpact(
        const SimulationSettings& stepSettings,
        const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew,
        const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xOld);

    float simulationBoundTOI(
        const SimulationSettings& stepSettings,
        const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew,
        const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xOld);

    float pointAabbExitTOI(const float3& p0, const float3& p1, const aabb& bounds);


    Eigen::VectorXf vertexBarrier(const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew, const SimulationSettings& stepSettings);
    Eigen::VectorXf vertexDistance(const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew, const SimulationSettings& stepSettings);
    Eigen::VectorXf vertexDistanceBound(const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew, const SimulationSettings& stepSettings);

    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> barrierDerivative(const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew, const SimulationSettings& stepSettings);
    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> boundBarrierDerivative(const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>& xNew, const SimulationSettings& stepSettings);

    Eigen::VectorXf barrier(
        const Eigen::VectorXf& distances,
        float dhat);


void springGradient(
    const std::vector<distanceconstraint>& springs, SimulationSettings& stepSettings);
private:
    SimulationContainer* simContainer;


    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> positions;
    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> velocities;
    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> positionIterate;
    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> gradient;
    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> inertaPrediction;
    

    Eigen::Matrix<float, Eigen::Dynamic, 1> masses;

};