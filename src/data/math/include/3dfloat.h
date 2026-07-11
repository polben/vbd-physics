#pragma once


#include "scalars_math.h"
#include <vector>

namespace Float3D{

    
    static float3 COM(const std::vector<float3>& points){
        float3 com = float3::Zero;

        for(int i = 0; i < points.size(); i++){
            com += points[i];
        }

        if(points.size() != 0){
            return com / points.size();
        }

        return com;
    }

    static mat3 Covariance(const std::vector<float3>& points, const float3& com)
    {
        float xx = 0.0f;
        float xy = 0.0f;
        float xz = 0.0f;
        float yy = 0.0f;
        float yz = 0.0f;
        float zz = 0.0f;

        for (const float3& p : points)
        {
            const float3 d = p - com;

            xx += d.x * d.x;
            xy += d.x * d.y;
            xz += d.x * d.z;
            yy += d.y * d.y;
            yz += d.y * d.z;
            zz += d.z * d.z;
        }

        const float invN = 1.0f / static_cast<float>(points.size());

        xx *= invN;
        xy *= invN;
        xz *= invN;
        yy *= invN;
        yz *= invN;
        zz *= invN;

        return mat3::fromElements(
            xx, xy, xz,
            xy, yy, yz,
            xz, yz, zz
        );
    }

}