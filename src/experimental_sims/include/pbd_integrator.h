#pragma once

#include "base_integrator.h"
#include "color_utils.h"

#include <vector>

template<size_t SolverIterations>
class PBDIntegrator : public BaseIntegrator
{
public:
    PBDIntegrator(IntegrationSettings& settings)
        : BaseIntegrator(settings)
    {
    }

    float3 getColor() override
    {
        return Colors::Red;
    }

protected:

    void integratePositions(float dt) override
    {
        // Save previous positions for velocity update.
        const std::vector<float3> previousPositions = positions;

        // Predict positions using external forces (gravity only).
        for (size_t i = 0; i < positions.size(); ++i)
        {
            velocities[i] += settings.gravity * dt;
            positions[i] += velocities[i] * dt;
        }

        // Jacobi constraint solver.
        for (size_t iter = 0; iter < SolverIterations; ++iter)
        {
            projectConstraintsJacobi();
        }

        // Update velocities.
        for (size_t i = 0; i < positions.size(); ++i)
        {
            velocities[i] =
                (positions[i] - previousPositions[i]) / dt;
        }
    }

    void projectConstraintsJacobi()
    {
        constexpr float eps = 1e-6f;

        std::vector<float3> corrections(
            positions.size(),
            float3::Zero);

        std::vector<float> weights(
            positions.size(),
            0.0f);

        //
        // Spring constraints
        //
        for (const Spring& spring : springs)
        {
            const int a = spring.particleA;
            const int b = spring.particleB;

            float3 delta =
                positions[b] - positions[a];

            float length = delta.length();

            if (length < eps)
                continue;

            float3 direction =
                delta / length;

            float error =
                length - spring.restLength;

            float3 correction =
                0.5f * error * direction;

            corrections[a] += correction;
            corrections[b] -= correction;

            weights[a] += 1.0f;
            weights[b] += 1.0f;
        }

        //
        // Ground constraint
        //
        for (size_t i = 0; i < positions.size(); ++i)
        {
            if (positions[i].y < settings.groundHeight)
            {
                corrections[i].y +=
                    settings.groundHeight - positions[i].y;

                weights[i] += 1.0f;
            }
        }

        //
        // Apply averaged corrections.
        //
        for (size_t i = 0; i < positions.size(); ++i)
        {
            if (weights[i] > 0.0f)
            {
                positions[i] +=
                    corrections[i] / 4; // / weights[i]; //* 3.4;
            }
        }
    }

    std::string getName() override
    {
        return "PBD (Jacobi)";
    }
};