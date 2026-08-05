
#pragma once

#include "base_integrator.h"
#include "color_utils.h"

#include <cmath>
#include <string>
#include <vector>

class GradientIntegrator final
    : public BaseIntegrator {
public:

    explicit GradientIntegrator(
        IntegrationSettings& settings
    )
        : BaseIntegrator(settings)
    {
    }

    float3 getColor() override {
        return Colors::RGB;
    }

protected:
    void integratePositions(float dt) override {
        if (dt <= 0.0f || !std::isfinite(dt)) {
            return;
        }

        std::vector<float3> oldVelocities = velocities;
        std::vector<float3> oldPositions = positions;

        std::vector<float3> guess(oldPositions.size());

        for (size_t i = 0; i < positions.size(); ++i){
            guess[i] = positions[i] + dt * velocities[i];
        }

        constexpr int iterations = 5;
        constexpr float alpha = 0.5f;

        for (int k = 0; k < iterations; ++k)
        {
            std::vector<float3> dx = positionChange(
                guess,
                oldPositions,
                oldVelocities,
                dt);

            /*std::vector<float3> dxDual = positionChange(
                guess,
                oldPositions,
                oldVelocities,
                dt);*/

            for (size_t i = 0; i < guess.size(); ++i)
                guess[i] += alpha * dx[i];
        }

        // displacement between xN and xN+1
        for (size_t i = 0; i < positions.size(); ++i){
            velocities[i] = (guess[i] - oldPositions[i]) / dt;
        }

        // update positions
        for(int i = 0; i < oldPositions.size(); i++){
            positions[i] = guess[i];
        }

        // fix row in place
        if(false){
            for(int i = 0; i < 7; i++){
                positions[i] = oldPositions[i];
                velocities[i] = oldVelocities[i];
            }
        }

    }

    std::string getName() override {
        return
            "implicit euler";
    }

private:

    /*
        Residual:
            How far am i from a solution x* satisfying implcicit euler:
            residual(x) : R^3 = guess - xn - vn*dt - M-1*f(guess)*dt^2

    */
    std::vector<float3> residual(
        const std::vector<float3>& guess,
        // the next 3 appears in the implcicit euler.
        /*
            We are trying to find the root of: g(x) = guess - xn - vn*dt - M-1*f(guess)*dt^2, residual = 0
        */
        const std::vector<float3>& oldPositions,
        const std::vector<float3>& oldVelocities,
        float dt
    ){
        std::vector<float3> forces = forceAtPositions(guess);

        std::vector<float3> residualError(guess.size());
        for(int i = 0; i < residualError.size(); i++){
            residualError[i] = 
                guess[i] - oldPositions[i] - oldVelocities[i] * dt - 1/*mass=1*/ * forces[i] * dt * dt;
        }

        return residualError;
    }

    std::vector<float3> positionChange(
        const std::vector<float3>& guess,
        const std::vector<float3>& oldPositions,
        const std::vector<float3>& oldVelocities,
        float dt)
    {
        constexpr float eps = 1e-4f;

        std::vector<float3> step(guess.size(), float3(0.0f));

        const auto r = residual(
            guess,
            oldPositions,
            oldVelocities,
            dt);

        for (size_t i = 0; i < guess.size(); ++i)
        {
            // x direction
            {
                std::vector<float3> perturbed = guess;
                perturbed[i].x += eps;

                auto rp = residual(
                    perturbed,
                    oldPositions,
                    oldVelocities,
                    dt);

                float d = (rp[i].x - r[i].x) / eps;

                if (std::abs(d) > 1e-8f)
                    step[i].x = -r[i].x / d;
            }

            // y direction
            {
                auto perturbed = guess;
                perturbed[i].y += eps;

                auto rp = residual(
                    perturbed,
                    oldPositions,
                    oldVelocities,
                    dt);

                float d = (rp[i].y - r[i].y) / eps;

                if (std::abs(d) > 1e-8f)
                    step[i].y = -r[i].y / d;
            }

            // z direction
            {
                auto perturbed = guess;
                perturbed[i].z += eps;

                auto rp = residual(
                    perturbed,
                    oldPositions,
                    oldVelocities,
                    dt);

                float d = (rp[i].z - r[i].z) / eps;

                if (std::abs(d) > 1e-8f)
                    step[i].z = -r[i].z / d;
            }
        }

        return step;
    }
    
    
};
