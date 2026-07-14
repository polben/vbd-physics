
#pragma once

#include "base_integrator.h"
#include "color_utils.h"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

template<std::size_t IterationCount>
class PredictorIntegrator final
    : public BaseIntegrator {
public:
    static_assert(
        IterationCount > 0,
        "SubstepCount must be greater than zero."
    );

    explicit PredictorIntegrator(
        IntegrationSettings& settings
    )
        : BaseIntegrator(settings)
    {
    }

    float3 getColor() override {
        return Colors::Red;
    }

protected:
    void integratePositions(float dt) override {
        if (dt <= 0.0f || !std::isfinite(dt)) {
            return;
        }

        int iterations = IterationCount;

        // std::cout << iterations << std::endl;

        std::vector<float3> predictedForces = forceAtPositions(positions);
        std::vector<float3> predictedPositions = positions;
        std::vector<float3> predictedVelocities = velocities;

        for(int it = 0; it < iterations; it++){
            for(int i = 0; i < positions.size(); i++){
                predictedPositions[i] = positions[i] + predictedVelocities[i] * dt; // + 1.0 / 2.0 * predictedForces[i] * dt * dt;
                predictedVelocities[i] = velocities[i] + predictedForces[i] * dt;
            }

            std::vector<float3> nextForces = forceAtPositions(predictedPositions);

            for(int i = 0; i < positions.size(); i++){
                predictedForces[i] = (predictedForces[i] * 0.9 + nextForces[i] * 0.1);
            }
        }

        for(int i = 0; i < positions.size(); i++){
            positions[i] = predictedPositions[i];
            velocities[i] = predictedVelocities[i];
        }
    }

    std::string getName() override {
        return
            "predictor"
            + std::to_string(IterationCount)
            + " substeps";
    }

private:
    
};
