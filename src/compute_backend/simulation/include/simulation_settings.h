#pragma once

#include "double_math.h"
#include "scalars_math.h"

class SimulationSettings{

public:

    double deltaTime = 0.01;

    inline static double volumebarrierepsilon = 0.001;
    double groundHeight = 0.0;

    double grabstiffness = 1000000.0;
    double groundStiffness = 1000000.0;
    double volumebarriersiffness = 1000000.0;
    
    double springStiffness = 1000000.0;
    double volumeStiffness = 100000.0;

    inline static bool doInerta = true;
    inline static bool doGravity = true;
    inline static bool doSprings = true;
    inline static bool doGroundField = true;
    inline static bool doVolume = true;

    int substeps = 1;
    aabb bounds = aabb(float3(-10, groundHeight, -10), float3(10, 20, 10));
    dvec3 gravity = dvec3(0, -9.81, 0);

};