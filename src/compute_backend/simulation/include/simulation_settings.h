#pragma once

#include "double_math.h"
#include "scalars_math.h"

class SimulationSettings{

public:
    int substeps = 1;
    double deltaTime = 0.01;
    aabb bounds = aabb(float3(-10, 0, -10), float3(10, 20, 10));
    dvec3 gravity = dvec3(0, -9.81, 0);
    double groundStiffness = 10000.0;
    double groundHeight = 0.0;
    double springStiffness = 10000.0;
    double volumeStiffness = 10000.0;
};