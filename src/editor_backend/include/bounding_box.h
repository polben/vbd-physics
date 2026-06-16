#pragma once

#include "scalars_math.h"
#include "input.h"

#include <vector>

class Transform;

class BoundingBox {

public:
    BoundingBox() {}

    virtual void input(Transform* transform, Input& input) = 0;

    std::vector<float3> getRenderLines() const {
        std::vector<float3> lines;

        const float3 min = bound.min;
        const float3 max = bound.max;

        const float3 p000 = float3(min.x, min.y, min.z);
        const float3 p001 = float3(min.x, min.y, max.z);
        const float3 p010 = float3(min.x, max.y, min.z);
        const float3 p011 = float3(min.x, max.y, max.z);

        const float3 p100 = float3(max.x, min.y, min.z);
        const float3 p101 = float3(max.x, min.y, max.z);
        const float3 p110 = float3(max.x, max.y, min.z);
        const float3 p111 = float3(max.x, max.y, max.z);

        // Bottom face
        lines.push_back(p000);
        lines.push_back(p100);

        lines.push_back(p100);
        lines.push_back(p101);

        lines.push_back(p101);
        lines.push_back(p001);

        lines.push_back(p001);
        lines.push_back(p000);

        // Top face
        lines.push_back(p010);
        lines.push_back(p110);

        lines.push_back(p110);
        lines.push_back(p111);

        lines.push_back(p111);
        lines.push_back(p011);

        lines.push_back(p011);
        lines.push_back(p010);

        // Vertical edges
        lines.push_back(p000);
        lines.push_back(p010);

        lines.push_back(p100);
        lines.push_back(p110);

        lines.push_back(p101);
        lines.push_back(p111);

        lines.push_back(p001);
        lines.push_back(p011);

        return lines;
    }

    std::vector<float3> getRenderLineColors() const {
        std::vector<float3> colors;

        const float3 color = float3(1.0f, 1.0f, 0.0f);

        // 12 lines * 2 points per line = 24 colors
        for (int i = 0; i < 24; i++) {
            colors.push_back(color);
        }

        return colors;
    }

protected:
    aabb bound;
};