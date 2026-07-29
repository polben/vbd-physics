#pragma once


#include "graphics_data.h"
#include "scalars_math.h"
#include "user_input.h"

class BaseWidget;

class InteractionUtil{

public:
    InteractionUtil();
    
    void LinearDrag(UserInput* input, BaseWidget* widget, 
        float3* dragDelta, float3* dragTotal, 
        float3* initNormal = nullptr, float3* initLocalNormal = nullptr,
        float3* initDirection = nullptr,  GraphicsData* debugData = nullptr);

private:
    float3 closestPointOnLine(float3 lineStart, float3 lineDir, ray ray);

private:
    float3 dragStart3D;
    float3 dragStartDirection;
    float3 previousDragVector;
    float3 dragStartNormal;
    float3 dragStartLocalNormal;
};