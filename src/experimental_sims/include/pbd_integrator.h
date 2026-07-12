#pragma once


#include "base_integrator.h"
#include <iostream>

class PBDIntegrator : public BaseIntegrator{

public:
    PBDIntegrator(IntegrationSettings& settings) : BaseIntegrator(settings){


    }

protected:

    void integratePositions(float dt) override{
        
        

    }

    std::string getName() override{
        return "pbd";

    }

};