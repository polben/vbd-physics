#pragma once

#include "base_integrator.h"
#include "color_utils.h"
#include <iostream>



template<std::size_t SubstepCount>
class VelocityVerlet final : public BaseIntegrator {
public:
    explicit VelocityVerlet(
        IntegrationSettings& settings
    )
        : BaseIntegrator(settings)
    {
    }

    float3 getColor() override{
        return Colors::White;
    }

protected:
    void integratePositions(float dt) override
    {
        const float substepDt =
            dt / static_cast<float>(SubstepCount);

        for(int s = 0; s < SubstepCount; s++){

            const std::vector<float3> oldForces =
                forceAtPositions(positions);

            const float halfDtSquared =
                0.5f * substepDt * substepDt;

            for (std::size_t i = 0; i < positions.size(); ++i) {
                positions[i] +=
                    velocities[i] * substepDt
                    + oldForces[i] * halfDtSquared;
            }

            const std::vector<float3> newForces =
                forceAtPositions(positions);

            const float halfDt = 0.5f * substepDt;

            for (std::size_t i = 0; i < velocities.size(); ++i) {
                velocities[i] +=
                    (oldForces[i] + newForces[i])
                    * halfDt;
            }
        }


    }

    std::string getName() override{
        return "velocity verlet";

    }
};