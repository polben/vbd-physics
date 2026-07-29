#pragma once

#include "scalars_math.h"
#include "obb.h"
#include <vector>

class RayUtils{

public:

    static void ClosestPointOnSphere(
        ray r,
        float3 center,
        float radius,
        float3* intersection,
        float3* normal,
        bool* intersected
    );

    

    static bool IntersectsAABBs(ray& ray, const std::vector<aabb>& abs, float3* outIntersection, float3* outIntersectionNormal);
    

    static bool IntersectsAABB(ray& ray, const aabb& ab, float3* outIntersection = nullptr, float3* outIntersectionNormal = nullptr);

    static bool IntersectsOBB(
        ray& ray,
        const obb& ob,
        float3* outIntersection = nullptr,
        float3* outIntersectionNormal = nullptr,
        float3* outIntersectionNormalLocal = nullptr
    );

    static bool IntersectsOBBs(
        ray& ray, 
        const std::vector<obb>& obs, 
        float3* outIntersection = nullptr,
        float3* outIntersectionNormal = nullptr, 
        float3* outIntersectionNormalLocal = nullptr
    );




private:
    static bool axisTest(
        float rayOrigin,
        float rayDirection,
        float boxMin,
        float boxMax,
        float& tMin,
        float& tMax
    );

    static bool rayIntersectsAABB(
        const ray& r,
        const aabb& box,
        float& distance
    );

    
};