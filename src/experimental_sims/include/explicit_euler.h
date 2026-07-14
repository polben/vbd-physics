#pragma once


#include "base_integrator.h"
#include "color_utils.h"
#include <vector>
#include <iostream>

template<std::size_t SubstepCount>
class ExplicitEuler : public BaseIntegrator{

public:
    ExplicitEuler(IntegrationSettings& settings) : BaseIntegrator(settings){



    }

    float3 getColor() override{
        return Colors::Red;
    }

protected:

    void integratePositions(float dt) override{

        const float substepDt =
            dt / static_cast<float>(SubstepCount);

        for(int s = 0; s < SubstepCount; s++){
            std::vector<float3> oldPositions = positions;
            std::vector<float3> oldVelocities = velocities;

            std::vector<float3> forces = forceAtPositions(oldPositions);

            for(int i = 0; i < positions.size(); i++){
                positions[i] = oldPositions[i] + oldVelocities[i] * substepDt;
                velocities[i] = oldVelocities[i] + forces[i] * substepDt;
            }
        }


    }

    std::string getName() override{
        return "explicit euler";

    }



};