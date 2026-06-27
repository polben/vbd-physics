#pragma once

#include <vector>
#include <cmath>
#include "scalars_math.h"

namespace LineUtils
{
    
class LineData
{
public:
    std::vector<float3> positions;
    std::vector<float3> colors;

    void clear(){
        positions.clear();
        colors.clear();
        
    }
    void appendTo(
        std::vector<float3>& targetPositions,
        std::vector<float3>& targetColors) const
    {
        targetPositions.insert(
            targetPositions.end(),
            positions.begin(),
            positions.end()
        );

        targetColors.insert(
            targetColors.end(),
            colors.begin(),
            colors.end()
        );
    }

    void append(const LineData& other)
    {
        positions.insert(
            positions.end(),
            other.positions.begin(),
            other.positions.end()
        );

        colors.insert(
            colors.end(),
            other.colors.begin(),
            other.colors.end()
        );
    }

    LineData& operator+=(const LineData& other)
    {
        append(other);
        return *this;
    }

    static LineData concat(const LineData& a, const LineData& b)
    {
        LineData result = a;
        result.append(b);
        return result;
    }

    bool empty() const
    {
        return positions.empty();
    }

    size_t lineCount() const
    {
        return positions.size() / 2;
    }
};

    inline void addLine(
        LineData& out,
        const float3& a,
        const float3& b,
        const float3& color)
    {
        out.positions.push_back(a);
        out.positions.push_back(b);

        out.colors.push_back(color);
        out.colors.push_back(color);
    }

    inline LineData boundingBox(
        const float3& min,
        const float3& max,
        const float3& color)
    {
        LineData out;

        const float3 p000 = float3(min.x, min.y, min.z);
        const float3 p001 = float3(min.x, min.y, max.z);
        const float3 p010 = float3(min.x, max.y, min.z);
        const float3 p011 = float3(min.x, max.y, max.z);

        const float3 p100 = float3(max.x, min.y, min.z);
        const float3 p101 = float3(max.x, min.y, max.z);
        const float3 p110 = float3(max.x, max.y, min.z);
        const float3 p111 = float3(max.x, max.y, max.z);

        // Bottom face
        addLine(out, p000, p100, color);
        addLine(out, p100, p101, color);
        addLine(out, p101, p001, color);
        addLine(out, p001, p000, color);

        // Top face
        addLine(out, p010, p110, color);
        addLine(out, p110, p111, color);
        addLine(out, p111, p011, color);
        addLine(out, p011, p010, color);

        // Vertical edges
        addLine(out, p000, p010, color);
        addLine(out, p100, p110, color);
        addLine(out, p101, p111, color);
        addLine(out, p001, p011, color);

        return out;
    }

    inline float dot(const float3& a, const float3& b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    inline float3 cross(const float3& a, const float3& b)
    {
        return float3(
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x
        );
    }

    inline float length(const float3& v)
    {
        return std::sqrt(dot(v, v));
    }

    inline float3 normalize(const float3& v)
    {
        const float len = length(v);

        if (len <= 0.000001f)
            return float3(0.0f, 1.0f, 0.0f);

        return v / len;
    }

    inline LineData Arrow(
        const float3& direction,
        const float3& origin,
        const float3& color,
        float arrowLength = 1.0f,
        float coneWidth = 0.1f,
        int coneResolution = 16)
    {
        LineData out;

        if (arrowLength <= 0.0f)
            return out;

        coneResolution = std::max(coneResolution, 3);

        const float3 dir = normalize(direction);

        const float coneLength = arrowLength * 0.25f;
        const float shaftLength = arrowLength - coneLength;

        const float3 tip = origin + dir * arrowLength;
        const float3 coneBaseCenter = origin + dir * shaftLength;

        // Shaft
        addLine(out, origin, coneBaseCenter, color);

        // Build an orthonormal basis around dir.
        const float3 reference =
            std::fabs(dir.y) < 0.99f
                ? float3(0.0f, 1.0f, 0.0f)
                : float3(1.0f, 0.0f, 0.0f);

        const float3 right = normalize(cross(reference, dir));
        const float3 up = normalize(cross(dir, right));

        const float twoPi = 6.28318530718f;

        std::vector<float3> basePoints;
        basePoints.reserve(coneResolution);

        for (int i = 0; i < coneResolution; ++i)
        {
            const float angle = twoPi * static_cast<float>(i) / static_cast<float>(coneResolution);

            const float x = std::cos(angle) * coneWidth;
            const float y = std::sin(angle) * coneWidth;

            const float3 p = coneBaseCenter + right * x + up * y;
            basePoints.push_back(p);
        }

        for (int i = 0; i < coneResolution; ++i)
        {
            const int next = (i + 1) % coneResolution;

            // Cone base ring
            addLine(out, basePoints[i], basePoints[next], color);

            // Cone side edge
            addLine(out, basePoints[i], tip, color);
        }

        return out;
    }
}