#pragma once

#include "scalars_math.h"

class SimulationSettings{

public:
    int substeps = 1;
    double deltaTime = 0.0001;
    aabb bounds = aabb(float3(-10, 0, -10), float3(10, 20, 10));

};