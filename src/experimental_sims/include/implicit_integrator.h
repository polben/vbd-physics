
#pragma once

#include "base_integrator.h"
#include "color_utils.h"

#include <cmath>
#include <string>

class ImplicitIntegrator final
    : public BaseIntegrator {
public:

    explicit ImplicitIntegrator(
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


    }

    std::string getName() override {
        return
            "implicit euler";
    }

private:
    
};
