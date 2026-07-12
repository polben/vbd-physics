
#pragma once

#include "base_integrator.h"
#include "color_utils.h"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

template<std::size_t SubstepCount>
class SubsteppedSemiImplicitEuler final
    : public BaseIntegrator {
public:
    static_assert(
        SubstepCount > 0,
        "SubstepCount must be greater than zero."
    );

    explicit SubsteppedSemiImplicitEuler(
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

        const float substepDt =
            dt / static_cast<float>(SubstepCount);

        for (
            std::size_t substep = 0;
            substep < SubstepCount;
            ++substep
        ) {
            semiImplicitEulerStep(substepDt);
        }
    }

    std::string getName() override {
        return
            "semi-implicit euler "
            + std::to_string(SubstepCount)
            + " substeps";
    }

private:
    void semiImplicitEulerStep(float dt) {
        const std::size_t count =
            positions.size();

        if (velocities.size() != count) {
            return;
        }

        const std::vector<float3> forces =
            forceAtPositions(positions);

        if (forces.size() != count) {
            return;
        }

        for (
            std::size_t i = 0;
            i < count;
            ++i
        ) {
            velocities[i] += forces[i] * dt;
            positions[i] += velocities[i] * dt;
        }
    }
};
