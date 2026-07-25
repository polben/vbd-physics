#pragma once

#include "scalars_math.h"
#include "obb.h"
#include "transform.h"
#include <vector>


class RayUtils{

public:

    static bool IntersectsTransform(ray& ray, Transform* transform, float3* outIntersection = nullptr, float* outIntersectionDistance = nullptr, float3* outIntersectionNormal = nullptr, aabb* totalBounds = nullptr){
        
        aabb transformBound = transform->BoundingAABB();

        if(totalBounds){
            *totalBounds = transformBound;
        }

        float3 intersection;
        float3 normal;
        if(IntersectsAABB(ray, transformBound, &intersection, &normal)){

            if(outIntersection){
                *outIntersection = intersection;
            }

            if(outIntersectionNormal){
                *outIntersectionNormal = normal;
            }

            if(outIntersectionDistance){
                *outIntersectionDistance = float3::distance(ray.origin, intersection);;
            }

            return true;
        }

        return false;
    }

    static bool IntersectsAABBs(ray& ray, const std::vector<aabb>& abs, float3* outIntersection, float3* outIntersectionNormal){
        float3 minInt = ray.origin;
        float minDist = 1e10f;
        float3 minIntersectionNormal;

        bool intersectsAny = false;

        for(const aabb& ab : abs){
            float3 intPoint;
            float3 intersectionPointNormal;
            bool intersects = IntersectsAABB(ray, ab, &intPoint, &intersectionPointNormal);

            if(intersects){
                intersectsAny = true;

                float distance = float3::distance(intPoint, ray.origin);
                if(distance < minDist){
                    minDist = distance;
                    minInt = intPoint;
                    minIntersectionNormal = intersectionPointNormal;
                }
            }
        }

        if(intersectsAny){
            if(outIntersection){
                *outIntersection = minInt;
            }

            if(outIntersectionNormal){
                *outIntersectionNormal = minIntersectionNormal;
            }
        }

        return intersectsAny;
    }
    

    static bool IntersectsAABB(ray& ray, const aabb& ab, float3* outIntersection = nullptr, float3* outIntersectionNormal = nullptr){
        float distance;
        bool intersects = rayIntersectsAABB(ray, ab, distance);

        if(!intersects){
            if(outIntersection){
                *outIntersection = ray.origin;
            }

            return false;
        }


        float3 intersection = ray.origin + ray.dir * distance;

        if(outIntersection){
            *outIntersection = intersection;
        }

        if(outIntersectionNormal){
            *outIntersectionNormal = ab.NormalAt(intersection);
        }

        return true;
    }

    static bool IntersectsOBB(
        ray& ray,
        const obb& ob,
        float3* outIntersection = nullptr,
        float3* outIntersectionNormal = nullptr,
        float3* outIntersectionNormalLocal = nullptr
    )
    {
        if (ray::equal(ray, ray::NullRay())) {
            if(outIntersection){
                *outIntersection = ray.origin;
            }

            if(outIntersectionNormal){
                *outIntersectionNormal = float3::Zero;
            }

            return false;
        }

        const quaternion invRotation = quaternion::inverse(ob.Rotation());

        const float3 localOrigin = invRotation * (ray.origin - ob.Position());
        const float3 localDir    = invRotation * ray.dir;

        const float3 halfSize = ob.Size() * 0.5f;

        float tMin = 0.0f;
        float tMax = 100000.0f;

        bool intersects =
            axisTest(localOrigin.x, localDir.x, -halfSize.x, halfSize.x, tMin, tMax) &&
            axisTest(localOrigin.y, localDir.y, -halfSize.y, halfSize.y, tMin, tMax) &&
            axisTest(localOrigin.z, localDir.z, -halfSize.z, halfSize.z, tMin, tMax);

        if (!intersects) {
            if(outIntersection){
                *outIntersection = ray.origin;
            }

            if(outIntersectionNormal){
                *outIntersectionNormal = float3::Zero;
            }

            return false;
        }

        float distance = tMin;

        float3 intersection = ray.origin + ray.dir * distance;

        if(outIntersection){
            *outIntersection = intersection;
        }

        if(outIntersectionNormal){
            *outIntersectionNormal = ob.NormalAt(intersection);
        }
       
        if(outIntersectionNormalLocal){
            *outIntersectionNormalLocal = invRotation * ob.NormalAt(intersection);
        }

        return true;
    }

    static bool IntersectsOBBs(
        ray& ray, 
        const std::vector<obb>& obs, 
        float3* outIntersection = nullptr,
        float3* outIntersectionNormal = nullptr, 
        float3* outIntersectionNormalLocal = nullptr
    ){
        float3 minInt = ray.origin;
        float minDist = 1e10f;
        float3 minIntersectionNormal;
        float3 minIntersectionNormalLocal;


        bool intersectsAny = false;
        

        for(const obb& ob : obs){
            float3 intPoint;
            float3 intersectionPointNormal;
            float3 intersectionNormalLocal;
            bool intersects = IntersectsOBB(ray, ob, &intPoint, &intersectionPointNormal, &intersectionNormalLocal);

            if(intersects){
                intersectsAny = true;

                float distance = float3::distance(intPoint, ray.origin);
                if(distance < minDist){
                    minDist = distance;
                    minInt = intPoint;
                    minIntersectionNormal = intersectionPointNormal;
                    minIntersectionNormalLocal = intersectionNormalLocal;
                }
            }
        }

        if(intersectsAny){
            if(outIntersection){
                *outIntersection = minInt;
            }

            if(outIntersectionNormal){
                *outIntersectionNormal = minIntersectionNormal;
            }

            if(outIntersectionNormalLocal){
                *outIntersectionNormalLocal = minIntersectionNormalLocal;
            }
        }

        return intersectsAny;
    }




private:
    static bool axisTest(
        float rayOrigin,
        float rayDirection,
        float boxMin,
        float boxMax,
        float& tMin,
        float& tMax
    ) {
        const float epsilon = 0.00001f;

        if (std::abs(rayDirection) < epsilon) {
            return rayOrigin >= boxMin && rayOrigin <= boxMax;
        }

        const float invDirection = 1.0f / rayDirection;

        float t1 = (boxMin - rayOrigin) * invDirection;
        float t2 = (boxMax - rayOrigin) * invDirection;

        if (t1 > t2) {
            std::swap(t1, t2);
        }

        tMin = std::max(tMin, t1);
        tMax = std::min(tMax, t2);

        return tMin <= tMax;
    }

    static bool rayIntersectsAABB(
        const ray& r,
        const aabb& box,
        float& distance
    ) {
        if (ray::equal(r, ray::NullRay())) {
            return false;
        }

        float tMin = 0.0f;
        float tMax = 100000.0f;

        const bool hit =
            axisTest(r.origin.x, r.dir.x, box.min.x, box.max.x, tMin, tMax)
            && axisTest(r.origin.y, r.dir.y, box.min.y, box.max.y, tMin, tMax)
            && axisTest(r.origin.z, r.dir.z, box.min.z, box.max.z, tMin, tMax);

        if (!hit) {
            return false;
        }

        distance = tMin;

        return true;
    }

    
};