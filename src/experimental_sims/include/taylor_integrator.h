#pragma once

#include "base_integrator.h"
#include "color_utils.h"
#include <iostream>
#include <vector>


class TaylorIntegrator final : public BaseIntegrator {
public:
    explicit TaylorIntegrator(
        IntegrationSettings& settings
    )
        : BaseIntegrator(settings)
    {
    }

    float3 getColor() override{
        return Colors::Blue;
    }
protected:
    float numDiffEpsilon = 0.0001;



    void integratePositions(float dt) override
    {
        if (dt <= 0.0f) {
            return;
        }

        std::vector<float3> forces =
            forceAtPositions(positions);

        std::vector<float3> jerks =
            calculateJerk(
                positions,
                velocities,
                numDiffEpsilon
            );

        std::vector<float3> snaps =
            calculateSnap(
                positions,
                velocities,
                forces,
                numDiffEpsilon
            );

        const float dt2 = dt * dt;
        const float dt3 = dt2 * dt;
        const float dt4 = dt3 * dt;

        for (std::size_t i = 0; i < positions.size(); ++i) {

            
            //Semi implicit style, but does not work, just as unstable
            /*velocities[i] =
                velocities[i]
                + forces[i] * dt
                + jerks[i]         * ((1.0f / 2.0f) * dt2)
                + snaps[i]         * ((1.0f / 6.0f) * dt3)
                ;

            positions[i] += velocities[i] * dt;
            */
            

            

            
            //STABLE TAYLOR
            positions[i] =
                positions[i]
                + velocities[i]     * dt
                + forces[i] * (0.5f * dt2)
                + jerks[i]         * ((1.0f / 6.0f) * dt3)
                + snaps[i]         * ((1.0f / 24.0f) * dt4)
                ;

            velocities[i] =
                velocities[i]
                + forces[i] * dt
                + jerks[i]         * (0.5f * dt2)
                + snaps[i]         * ((1.0f / 6.0f) * dt3)
                ;
            
        }
    }

    std::string getName() override{
        return "taylor";

    }

    std::vector<float3> calculateJerk(
        const std::vector<float3>& particlePositions,
        const std::vector<float3>& particleVelocities,
        float epsilon
    ) const
    {
        const std::size_t count =
            particlePositions.size();

        std::vector<float3> positionsForward =
            particlePositions;

        std::vector<float3> positionsBackward =
            particlePositions;


        bool has0Velocity = false;

        for (std::size_t i = 0; i < count; ++i) {
            positionsForward[i] =
                particlePositions[i]
                + particleVelocities[i] * epsilon;

            positionsBackward[i] =
                particlePositions[i]
                - particleVelocities[i] * epsilon;

        }

        std::vector<float3> result(
            count,
            float3::Zero
        );

        if(has0Velocity){
            std::cout << "!!! 0 velocity speed" << std::endl;

            return result;

        }

        const std::vector<float3> accelerationForward =
            forceAtPositions(
                positionsForward
            );

        const std::vector<float3> accelerationBackward =
            forceAtPositions(
                positionsBackward
            );

        

        const float inverseDifference =
            1.0f / (2.0f * epsilon);

        for (std::size_t i = 0; i < count; ++i) {
            result[i] =
                (accelerationForward[i]
                - accelerationBackward[i])
                * inverseDifference;
        }

        return result;
    }

    std::vector<float3> calculateSnap(
        const std::vector<float3>& particlePositions,
        const std::vector<float3>& particleVelocities,
        const std::vector<float3>& particleAccelerations,
        float epsilon
    ) const
    {
        const std::size_t count = particlePositions.size();

        if (particleVelocities.size() != count ||
            particleAccelerations.size() != count ||
            epsilon <= 0.0f) {
            return std::vector<float3>(count, float3::Zero);
        }

        std::vector<float3> positionsForward = particlePositions;
        std::vector<float3> positionsBackward = particlePositions;

        const float epsilon2 = epsilon * epsilon;

        for (std::size_t i = 0; i < count; ++i) {
            positionsForward[i] =
                particlePositions[i]
                + particleVelocities[i] * epsilon
                + particleAccelerations[i] * (0.5f * epsilon2);

            positionsBackward[i] =
                particlePositions[i]
                - particleVelocities[i] * epsilon
                + particleAccelerations[i] * (0.5f * epsilon2);
        }

        const std::vector<float3> accelerationForward =
            forceAtPositions(positionsForward);

        const std::vector<float3> accelerationBackward =
            forceAtPositions(positionsBackward);

        const float inverseEpsilonSquared = 1.0f / epsilon2;

        std::vector<float3> result(count, float3::Zero);

        for (std::size_t i = 0; i < count; ++i) {
            result[i] =
                (
                    accelerationForward[i]
                    - particleAccelerations[i] * 2.0f
                    + accelerationBackward[i]
                ) * inverseEpsilonSquared;
        }

        return result;
    }
};