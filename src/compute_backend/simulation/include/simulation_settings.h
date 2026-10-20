#pragma once

#include "double_math.h"
#include "scalars_math.h"

class SimulationSettings{

public:
    int substeps = 1;
    double deltaTime = 0.01;
    aabb bounds = aabb(float3(-10, 0, -10), float3(10, 20, 10));
    dvec3 gravity = dvec3(0, -9.81, 0);
    double groundStiffness = 100000.0;
    double groundHeight = 0.0;
    double springStiffness = 1000000.0;
    double volumeStiffness = 10000.0;
    inline static double volumebarrierepsilon = 0.01;
    double volumebarriersiffness = 1000000.0;
    double grabstiffness = 100000.0;

    inline static bool doInerta = true;
    inline static bool doGravity = true;
    inline static bool doSprings = true;
    inline static bool doGroundField = true;
    inline static bool doVolume = true;
    inline static bool doVolumeBarrier = true;
};