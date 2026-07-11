#pragma once


#include "editor/input.h"
#include "editor/ray_utils.h"
#include "widget_selector.h"

namespace WidgetUtils{

    

    /*static bool IntersectAABB(const Input& input, const aabb& ab, float3& outPoint){

        float distance;

        bool intersects = WidgetSelector::rayIntersectsAABB(input.mouseRay, ab, distance);
        if(!intersects){
            outPoint = float3::Zero;
            return false;
        }

        float3 intersection = input.mouseRay.origin + input.mouseRay.dir * distance;

        outPoint = intersection;

        return true;
    }*/

    /**/

    /*static bool IntersectsAABBs(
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
            float3 intPoint;
            bool intersects = RayUtils::IntersectsAABB(input.mouseRay, ab, intPoint);

            if (!intersects)
                continue;

            distance = float3::length(intPoint - input.mouseRay.origin);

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
    }*/

    
}