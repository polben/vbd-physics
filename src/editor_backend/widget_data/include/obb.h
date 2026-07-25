#pragma once

#include "scalars_math.h"


class obb{

public:

    obb(float3 position, float3 size){
        this->position = position;
        this->size = size;
        rotation = quaternion::Identity;
    }

    obb(float3 position, float3 size, quaternion rotation){
        this->position = position;
        this->size = size;
        this->rotation = rotation;
    }

    obb(const aabb& ab){
        position = (ab.max + ab.min) / 2.0f;
        size = (ab.max - ab.min);
        rotation = quaternion::Identity;
    }


    void rotateAroundPoint(quaternion rotationDelta, float3 worldPoint){
        float3 local = position - worldPoint;
        float3 newLocal = rotationDelta * local;
        position = worldPoint + newLocal;

        rotate(rotationDelta);
    }

    void setRotation(quaternion newRotation){
        rotation = newRotation;
    }

    void rotate(quaternion rotationDelta){
        rotation = rotationDelta * rotation;
    }

    aabb BoundAABB() const
    {
        const float3 halfSize = size * 0.5f;

        const float3 localCorners[8] =
        {
            float3(-halfSize.x, -halfSize.y, -halfSize.z),
            float3( halfSize.x, -halfSize.y, -halfSize.z),
            float3(-halfSize.x,  halfSize.y, -halfSize.z),
            float3( halfSize.x,  halfSize.y, -halfSize.z),

            float3(-halfSize.x, -halfSize.y,  halfSize.z),
            float3( halfSize.x, -halfSize.y,  halfSize.z),
            float3(-halfSize.x,  halfSize.y,  halfSize.z),
            float3( halfSize.x,  halfSize.y,  halfSize.z)
        };

        float3 worldCorner = position + rotation * localCorners[0];

        float3 minPoint = worldCorner;
        float3 maxPoint = worldCorner;

        for (int i = 1; i < 8; ++i)
        {
            worldCorner = position + rotation * localCorners[i];

            minPoint.x = std::min(minPoint.x, worldCorner.x);
            minPoint.y = std::min(minPoint.y, worldCorner.y);
            minPoint.z = std::min(minPoint.z, worldCorner.z);

            maxPoint.x = std::max(maxPoint.x, worldCorner.x);
            maxPoint.y = std::max(maxPoint.y, worldCorner.y);
            maxPoint.z = std::max(maxPoint.z, worldCorner.z);
        }

        return aabb(minPoint, maxPoint);
    }

public: //getters

    quaternion Rotation() const{
        return rotation;
    }

    float3 Position() const{
        return position;
    }

    float3 Size() const{
        return size;
    }

    float3 NormalAt(float3 worldPoint) const
    {
        const quaternion invRotation = quaternion::inverse(rotation);

        // Convert world-space point into OBB local space.
        const float3 localPoint = invRotation * (worldPoint - position);

        const float3 halfSize = size * 0.5f;

        const float distMinX = std::fabs(localPoint.x + halfSize.x);
        const float distMaxX = std::fabs(localPoint.x - halfSize.x);

        const float distMinY = std::fabs(localPoint.y + halfSize.y);
        const float distMaxY = std::fabs(localPoint.y - halfSize.y);

        const float distMinZ = std::fabs(localPoint.z + halfSize.z);
        const float distMaxZ = std::fabs(localPoint.z - halfSize.z);

        float bestDist = distMinX;
        float3 localNormal = -float3::X;

        if (distMaxX < bestDist) {
            bestDist = distMaxX;
            localNormal = float3::X;
        }

        if (distMinY < bestDist) {
            bestDist = distMinY;
            localNormal = -float3::Y;
        }

        if (distMaxY < bestDist) {
            bestDist = distMaxY;
            localNormal = float3::Y;
        }

        if (distMinZ < bestDist) {
            bestDist = distMinZ;
            localNormal = -float3::Z;
        }

        if (distMaxZ < bestDist) {
            bestDist = distMaxZ;
            localNormal = float3::Z;
        }

        // Convert local normal back to world space.
        return rotation * localNormal;
    }



private:

    
    float3 size;
    float3 position;
    quaternion rotation;

};