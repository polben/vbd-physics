#pragma once

#include "scalars_math.h"

class Input {
public:
    bool leftMouseDown = false;
    bool rightMouseDown = false;

    float3 mousePosition = float3(0);
    float3 mouseDelta = float3(0);

    float3 windowSize = float3(0);

    ray mouseRay = ray::NullRay();
};