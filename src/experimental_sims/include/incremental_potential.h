
#pragma once

#include "base_integrator.h"
#include "color_utils.h"

#include <cmath>
#include <string>
#include <vector>

class IncrementalPotential final
    : public BaseIntegrator {
public:

    explicit IncrementalPotential(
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

        std::vector<float3> oldVelocities = this->velocities;
        std::vector<float3> oldPositions = this->positions;

        std::vector<Spring>& sprigns = getSprings();
        Spring s;
        int a = s.particleA;
        int b = s.particleB;
        float restLen = s.restLength;

        // masses are 1 everywhere, but include mass matrix

        
    }

    std::string getName() override {
        return
            "implicit euler";
    }

private:

   
    
    
};
