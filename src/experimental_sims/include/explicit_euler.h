#pragma once


#include "base_integrator.h"
#include "color_utils.h"
#include <vector>
#include <iostream>

class ExplicitEuler : public BaseIntegrator{

public:
    ExplicitEuler(IntegrationSettings& settings) : BaseIntegrator(settings){



    }

    float3 getColor() override{
        return Colors::Red;
    }

protected:

    void integratePositions(float dt) override{

        std::vector<float3> oldPositions = positions;
        std::vector<float3> oldVelocities = velocities;

        std::vector<float3> forces = forceAtPositions(oldPositions);

        for(int i = 0; i < positions.size(); i++){
            positions[i] = oldPositions[i] + oldVelocities[i] * dt;
            velocities[i] = oldVelocities[i] + forces[i] * dt;
        }


    }

    std::string getName() override{
        return "explicit euler";

    }



};