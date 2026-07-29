#include "ray_utils.h"

#include <iostream>

void RayUtils::ClosestPointOnSphere(
    ray r,
    float3 center,
    float radius,
    float3* point,
    float3* normal,
    bool* intersected
)
{
    if (intersected)
        *intersected = false;

    if (radius <= 0.0f)
    {
        std::cerr << "ClosestPointOnSphere: radius must be greater than zero\n";
        return;
    }

    float3 oc = r.origin - center;

    float a = float3::dot(r.dir, r.dir);
    float b = 2.0f * float3::dot(oc, r.dir);
    float c = float3::dot(oc, oc) - radius * radius;

    float discriminant = b * b - 4.0f * a * c;

    float3 p;

    if (discriminant >= 0.0f)
    {
        // Actual intersection exists
        float sqrtD = sqrtf(discriminant);

        float t0 = (-b - sqrtD) / (2.0f * a);
        float t1 = (-b + sqrtD) / (2.0f * a);

        float t = 0.0f;
        bool hasIntersection = false;

        if (t0 >= 0.0f)
        {
            t = t0;
            hasIntersection = true;
        }

        if (t1 >= 0.0f)
        {
            if (!hasIntersection || t1 < t)
                t = t1;

            hasIntersection = true;
        }

        if (hasIntersection)
        {
            if (intersected)
                *intersected = true;
            p = r.origin + t * r.dir;
        }
        else
        {
            // Sphere is behind the ray, fall through to closest point
            discriminant = -1.0f;
        }
    }

    if (discriminant < 0.0f)
    {
        // No intersection: closest surface point
        float t = float3::dot(center - r.origin, r.dir);
        t = std::max(t, 0.0f);

        float3 closest = r.origin + t * r.dir;
        float3 dir = closest - center;

        float len = float3::length(dir);

        if (len < 1e-6f)
        {
            // Ray passes through center.
            // Choose the forward-facing sphere point.
            dir = float3::normalizeSafe(r.dir);
        }
        else
        {
            dir /= len;
        }

        p = center + dir * radius;
    }

    if (point)
        *point = p;

    if (normal)
        *normal = float3::normalizeSafe(p - center);
}

bool RayUtils::IntersectsAABBs(ray& ray, const std::vector<aabb>& abs, float3* outIntersection, float3* outIntersectionNormal){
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

bool RayUtils::IntersectsAABB(ray& ray, const aabb& ab, float3* outIntersection, float3* outIntersectionNormal){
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

bool RayUtils::IntersectsOBB(
    ray& ray,
    const obb& ob,
    float3* outIntersection,
    float3* outIntersectionNormal,
    float3* outIntersectionNormalLocal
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

bool RayUtils::IntersectsOBBs(
    ray& ray, 
    const std::vector<obb>& obs, 
    float3* outIntersection,
    float3* outIntersectionNormal, 
    float3* outIntersectionNormalLocal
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




bool RayUtils::axisTest(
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

bool RayUtils::rayIntersectsAABB(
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

