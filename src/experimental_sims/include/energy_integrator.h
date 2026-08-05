
#pragma once

#include "base_integrator.h"
#include "color_utils.h"

#include <cmath>
#include <string>
#include <vector>

class EnergyIntegrator final
    : public BaseIntegrator {
public:

    explicit EnergyIntegrator(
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

        std::vector<float3> y = positions;

        for (size_t i = 0; i < positions.size(); ++i)
            y[i] += dt * velocities[i];

        positions = y;

        constexpr int iterations = 2;
        constexpr float alpha = 0.5f;

        for (int k = 0; k < iterations; ++k)
        {
            auto g = gradient(positions, y, dt);

            for (size_t i = 0; i < positions.size(); ++i)
                positions[i] -= alpha * g[i];
        }


        for (size_t i = 0; i < positions.size(); ++i)
            velocities[i] =
                (positions[i] - oldPositions[i]) / dt;

        // fix row in place
        for(int i = 0; i < 7; i++){
            positions[i] = oldPositions[i];
            velocities[i] = oldVelocities[i];

        }

    }

    std::string getName() override {
        return
            "energy integrator";
    }

private:
    
    std::vector<float3> gradient(
        const std::vector<float3>& x,
        const std::vector<float3>& y,
        float dt)
    {
        constexpr float eps = 1e-4f;

        std::vector<float3> g(
            x.size(),
            float3::Zero);

        for (size_t i = 0; i < x.size(); ++i)
        {
            for (int c = 0; c < 3; ++c)
            {
                std::vector<float3> xp = x;
                std::vector<float3> xm = x;

                switch (c)
                {
                case 0:
                    xp[i].x += eps;
                    xm[i].x -= eps;
                    break;

                case 1:
                    xp[i].y += eps;
                    xm[i].y -= eps;
                    break;

                case 2:
                    xp[i].z += eps;
                    xm[i].z -= eps;
                    break;
                }

                const float derivative =
                    (energy(xp, y, dt) - energy(xm, y, dt))
                    / (2.0f * eps);

                switch (c)
                {
                case 0:
                    g[i].x = derivative;
                    break;

                case 1:
                    g[i].y = derivative;
                    break;

                case 2:
                    g[i].z = derivative;
                    break;
                }
            }
        }

        return g;
    }

    float energy(
        const std::vector<float3>& x,
        const std::vector<float3>& y,
        float dt)
    {
        auto forces = forceAtPositions(x);

        float E = 0.0f;

        for (size_t i = 0; i < x.size(); ++i)
        {
            float3 r =
                x[i]
                - y[i]
                - dt * dt * forces[i];

            E += 0.5f * float3::dot(r,r);
        }

        return E;
    }

};
