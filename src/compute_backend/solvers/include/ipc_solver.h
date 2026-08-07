#pragma once


#include "compute_shader.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include "simulation_settings.h"
#include "solver_base.h"

#include <Eigen/Core>
#include <vector>

class IpcSolver : public SolverBase{

public:
    IpcSolver(SimulationContainer* simContainer);


    void Integrate(SimulationSettings& stepSettings) override;

private:

    std::unique_ptr<ComputeShader> gradientShader;


    Eigen::VectorXd gradient(const Eigen::VectorXd& x,const Eigen::VectorXd& y, double dt) const;


    Eigen::VectorXd inertialGradient(const Eigen::VectorXd& x, const Eigen::VectorXd& y) const;
    Eigen::VectorXd elasticGradient(const Eigen::VectorXd& x) const;
    Eigen::VectorXd groundGradient(const Eigen::VectorXd& x) const;
    void addSpringGradient(Eigen::VectorXd& gradient, const Eigen::VectorXd& x, const distanceconstraint& spring) const;
    Eigen::Vector3d positionAt(const Eigen::VectorXd& x, int particle) const;
    
    inline Eigen::Vector3d toEigen(const float3& v) const
    {
        return Eigen::Vector3d(v.x, v.y, v.z);
    }

    inline float3 fromEigen(const Eigen::Vector3d& v)
    {
        return float3(
            static_cast<float>(v.x()),
            static_cast<float>(v.y()),
            static_cast<float>(v.z()));
    }

    Eigen::VectorXd packPositions(std::vector<float3>& positions) const
    {
        Eigen::VectorXd x(3 * positions.size());

        for (size_t i = 0; i < positions.size(); ++i)
        {
            x.segment<3>(3 * i) = toEigen(positions[i]);
        }

        return x;
    }

    Eigen::VectorXd float3eigen(std::vector<float3> floats){
        Eigen::VectorXd x(3 * floats.size());

        for (size_t i = 0; i < floats.size(); ++i)
        {
            x.segment<3>(3 * i) = toEigen(floats[i]);
        }

        return x;
    }

    void unpackPositions(const Eigen::VectorXd& x, std::vector<float3>& positions)
    {
        for (size_t i = 0; i < positions.size(); ++i)
        {
            positions[i] = fromEigen(
                x.segment<3>(3 * i));
        }
    }

    void unpackVelocities(const Eigen::VectorXd& v, std::vector<float3>& velocities)
    {
        for (size_t i = 0; i < velocities.size(); ++i)
        {
            velocities[i] = fromEigen(
                v.segment<3>(3 * i));
        }
    }

    Eigen::VectorXd packVelocities(std::vector<float3>& velocities) const
    {
        Eigen::VectorXd v(3 * velocities.size());

        for (size_t i = 0; i < velocities.size(); ++i)
        {
            v.segment<3>(3 * i) = toEigen(velocities[i]);
        }

        return v;
    }

    SimulationContainer* simContainer;
};