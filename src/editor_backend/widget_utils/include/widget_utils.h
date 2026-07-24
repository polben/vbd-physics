#pragma once


#include "base_widget.h"
#include <memory>

namespace WidgetUtils{

    
    template<typename  T>
    static T* SubWidget(std::unique_ptr<BaseWidget>& widget){
        return dynamic_cast<T*>(widget.get());
    }

    template<typename  T>
    static T* SubWidget(BaseWidget* widget){
        return dynamic_cast<T*>(widget);
    }

    /*static bool IntersectAABB(const UserInput* input, const aabb& ab, float3& outPoint){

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
        UserInput* input,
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