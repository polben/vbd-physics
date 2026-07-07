#pragma once

#include "base_widget.h"
#include "input.h"
#include "widget_selector.h"

namespace WidgetUtils{

    

    static bool IntersectAABB(Input& input, aabb ab, float3& outPoint){

        float distance;

        bool intersects = WidgetSelector::rayIntersectsAABB(input.mouseRay, ab, distance);
        if(!intersects){
            outPoint = float3::Zero;
            return false;
        }

        float3 intersection = input.mouseRay.origin + input.mouseRay.dir * distance;

        outPoint = intersection;

        return true;
    }

    static float3 GetAABBIntersectionSide(float3 point, aabb ab)
    {
        float distMinX = fabs(point.x - ab.min.x);
        float distMaxX = fabs(point.x - ab.max.x);

        float distMinY = fabs(point.y - ab.min.y);
        float distMaxY = fabs(point.y - ab.max.y);

        float distMinZ = fabs(point.z - ab.min.z);
        float distMaxZ = fabs(point.z - ab.max.z);

        float bestDist = distMinX;
        float3 side = float3(-1, 0, 0);

        if (distMaxX < bestDist) {
            bestDist = distMaxX;
            side = float3(1, 0, 0);
        }

        if (distMinY < bestDist) {
            bestDist = distMinY;
            side = float3(0, -1, 0);
        }

        if (distMaxY < bestDist) {
            bestDist = distMaxY;
            side = float3(0, 1, 0);
        }

        if (distMinZ < bestDist) {
            bestDist = distMinZ;
            side = float3(0, 0, -1);
        }

        if (distMaxZ < bestDist) {
            bestDist = distMaxZ;
            side = float3(0, 0, 1);
        }

        return side;
    }

    static bool IntersectsAABBs(
        Input& input,
        const std::vector<aabb>& aabbs,
        float3& outPoint,
        float3& outNormal
    )
    {
        bool foundIntersection = false;

        float closestDistance = std::numeric_limits<float>::max();
        aabb closestAABB;
        float3 closestPoint = float3::Zero;

        for (const aabb& ab : aabbs)
        {
            float distance = 0.0f;

            bool intersects =
                WidgetSelector::rayIntersectsAABB(input.mouseRay, ab, distance);

            if (!intersects)
                continue;

            // Ignore intersections behind the ray origin, if your ray test does not already do this.
            if (distance < 0.0f)
                continue;

            if (distance < closestDistance)
            {
                closestDistance = distance;
                closestAABB = ab;
                closestPoint = input.mouseRay.origin + input.mouseRay.dir * distance;
                foundIntersection = true;
            }
        }

        if (!foundIntersection)
        {
            outPoint = float3::Zero;
            outNormal = float3::Zero;
            return false;
        }

        outPoint = closestPoint;
        outNormal = WidgetUtils::GetAABBIntersectionSide(closestPoint, closestAABB);

        return true;
    }

    
}