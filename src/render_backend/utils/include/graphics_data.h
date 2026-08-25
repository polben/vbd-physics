#pragma once

#include <vector>
#include "color_utils.h"
#include "graphics_primitives.h"
#include "scalars_math.h"
#include "obb.h"

class GraphicsData{
public:
    GraphicsData(){


    }


    static const GraphicsData Empty;

public:
    GraphicsData Scale(const float3& position, float newScale) const
    {
        GraphicsData out;

        auto ScalePoint = [&](const float3& p)
        {
            return position + (p - position) * newScale;
        };

        out.lines.reserve(lines.size());
        for (const LineData& line : lines)
        {
            out.lines.emplace_back(
                ScalePoint(line.a),
                ScalePoint(line.b),
                line.color);
        }

        out.circles.reserve(circles.size());
        for (const CircleData& circle : circles)
        {
            out.circles.emplace_back(
                ScalePoint(circle.position),
                circle.radius * newScale,
                circle.color,
                circle.thickness);
        }

        out.dots.reserve(dots.size());
        for (const DotData& dot : dots)
        {
            DotData scaled = dot;
            scaled.position = ScalePoint(dot.position);
            out.dots.push_back(scaled);
        }

        return out;
    }


    void Add(const GraphicsData& graphicsDataIn) {
        lines.insert(lines.end(),
                    graphicsDataIn.lines.begin(),
                    graphicsDataIn.lines.end());

        circles.insert(circles.end(),
                    graphicsDataIn.circles.begin(),
                    graphicsDataIn.circles.end());

        dots.insert(dots.end(),
                    graphicsDataIn.dots.begin(),
                    graphicsDataIn.dots.end());

        triangles.insert(triangles.end(),
                    graphicsDataIn.triangles.begin(),
                    graphicsDataIn.triangles.end());
    }

    void dropData(){
        lines.clear();
        circles.clear();
        dots.clear();
        triangles.clear();
    }

    void addLine(float3 a, float3 b, float3 color = Colors::White){
        lines.push_back(LineData(a, b, color));
    }   

    void addCircle(float3 position, float radius, float3 color = Colors::White, float thickness = -1.0f){
        if(thickness != 1.0f){
            circles.push_back(CircleData(position, radius, color, thickness));
        }else{
            circles.push_back(CircleData(position, radius, color));
            
        }
    }

    void addTriange(float3 v1, float3 v2, float3 v3, float3 color = Colors::RGB){
        TriangleData triangle(v1, v2, v3, color);
        triangles.push_back(triangle);
    }

    bool hasData () const {
        return !lines.empty() || !circles.empty() || !dots.empty() || !triangles.empty();
    }

    float3 com() const{
        
        int avg = 0;
        float3 cp = float3::Zero;
        for(const LineData& line : lines){
            cp += line.a;
        }

        if(lines.size() != 0){
            cp /= lines.size();
            avg += 1;
        }

        float3 cc = float3::Zero;

        for(const CircleData& circle : circles){
            cc += circle.position;
        }

        if(circles.size() != 0){
            cc /= circles.size();
            avg += 1;
        }

        float3 cd = float3::Zero;

        for(const DotData& dot : dots){
            cd += dot.position;
        }

        if(circles.size() != 0){
            cd /= circles.size();
            avg += 1;
        }

        float3 ct = float3::Zero;

        for(const TriangleData& triangle : triangles){
            ct += (triangle.v1 + triangle.v2 + triangle.v2) / 3.0;
        }

        if(triangles.size() != 0){
            ct /= triangles.size();
            avg += 1;
        }

        if(avg == 0){
            return float3::Zero;
        }
        
        return (cp + cc + cd + ct) / avg;
    }



public:
    std::vector<LineData> lines;
    std::vector<CircleData> circles;
    std::vector<DotData> dots;
    std::vector<TriangleData> triangles;
};

inline const GraphicsData GraphicsData::Empty{};

namespace Graphics {

static GraphicsData Ring(float3 axis, float radius, float3 color = Colors::White, int resolution = 16){
    GraphicsData ring;

    axis = float3::normalize(axis);

    float3 tangent =
        (fabs(axis.y) < 0.999f)
            ? float3::normalize(float3::cross(axis, float3(0, 1, 0)))
            : float3::normalize(float3::cross(axis, float3(1, 0, 0)));

    float3 bitangent = float3::cross(axis, tangent);

    const float twoPi = 6.28318530718f;

    for (int i = 0; i < resolution; ++i)
    {
        float a0 = twoPi * (float)i / resolution;
        float a1 = twoPi * (float)(i + 1) / resolution;

        float3 p0 = (cos(a0) * tangent + sin(a0) * bitangent) * radius;
        float3 p1 = (cos(a1) * tangent + sin(a1) * bitangent) * radius;

        ring.addLine(p0, p1, color);
    }

    return ring;
}



static GraphicsData Cone(
    const float3& direction,
    const float3& origin,
    const float3& color,
    float coneHeight = 1.0f,
    float coneWidth = 0.1f,
    int resolution = 16)
{
    GraphicsData out;

    if (coneHeight <= 0.0f)
        return out;

    resolution = std::max(resolution, 3);

    const float3 dir = float3::normalize(direction);

    const float3 tip = origin + dir * coneHeight;
    const float3 baseCenter = origin;

    // Build an orthonormal basis around dir.
    const float3 reference =
        std::fabs(dir.y) < 0.99f
            ? float3(0.0f, 1.0f, 0.0f)
            : float3(1.0f, 0.0f, 0.0f);

    const float3 right = float3::normalize(float3::cross(reference, dir));
    const float3 up = float3::normalize(float3::cross(dir, right));

    constexpr float twoPi = 6.28318530718f;

    std::vector<float3> basePoints;
    basePoints.reserve(resolution);

    for (int i = 0; i < resolution; ++i)
    {
        const float angle = twoPi * static_cast<float>(i) / static_cast<float>(resolution);

        const float x = std::cos(angle) * coneWidth;
        const float y = std::sin(angle) * coneWidth;

        basePoints.push_back(baseCenter + right * x + up * y);
    }

    for (int i = 0; i < resolution; ++i)
    {
        const int next = (i + 1) % resolution;

        // Base ring
        out.addLine(basePoints[i], basePoints[next], color);

        // Side edge
        out.addLine(basePoints[i], tip, color);
    }

    return out;
}

static GraphicsData Arrow(
    const float3& direction,
    const float3& origin,
    const float3& color,
    float arrowLength = 1.0f,
    float coneWidth = 0.1f,
    int coneResolution = 16)
{
    GraphicsData out;

    if (arrowLength <= 0.0f)
        return out;

    coneResolution = std::max(coneResolution, 3);

    const float3 dir = float3::normalize(direction);

    const float coneLength = arrowLength * 0.25f;
    const float shaftLength = arrowLength - coneLength;

    const float3 tip = origin + dir * arrowLength;
    const float3 coneBaseCenter = origin + dir * shaftLength;

    // Shaft
    out.addLine(origin, coneBaseCenter, color);

    // Build an orthonormal basis around dir.
    const float3 reference =
        std::fabs(dir.y) < 0.99f
            ? float3(0.0f, 1.0f, 0.0f)
            : float3(1.0f, 0.0f, 0.0f);

    const float3 right = float3::normalize(float3::cross(reference, dir));
    const float3 up = float3::normalize(float3::cross(dir, right));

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
        out.addLine(basePoints[i], basePoints[next], color);

        // Cone side edge
        out.addLine(basePoints[i], tip, color);
    }

    return out;
}

static GraphicsData Box(
    const double3& min,
    const double3& max,
    const double3& color = double3())
{
    GraphicsData out;

    const float3 p000 = float3(min.x, min.y, min.z);
    const float3 p001 = float3(min.x, min.y, max.z);
    const float3 p010 = float3(min.x, max.y, min.z);
    const float3 p011 = float3(min.x, max.y, max.z);

    const float3 p100 = float3(max.x, min.y, min.z);
    const float3 p101 = float3(max.x, min.y, max.z);
    const float3 p110 = float3(max.x, max.y, min.z);
    const float3 p111 = float3(max.x, max.y, max.z);

    // Bottom face
    out.addLine(p000, p100, float3(color.x, color.y, color.z));
    out.addLine(p100, p101, float3(color.x, color.y, color.z));
    out.addLine(p101, p001, float3(color.x, color.y, color.z));
    out.addLine(p001, p000, float3(color.x, color.y, color.z));

    // Top face
    out.addLine(p010, p110, float3(color.x, color.y, color.z));
    out.addLine(p110, p111, float3(color.x, color.y, color.z));
    out.addLine(p111, p011, float3(color.x, color.y, color.z));
    out.addLine(p011, p010, float3(color.x, color.y, color.z));

    // Vertical edges
    out.addLine(p000, p010, float3(color.x, color.y, color.z));
    out.addLine(p100, p110, float3(color.x, color.y, color.z));
    out.addLine(p101, p111, float3(color.x, color.y, color.z));
    out.addLine(p001, p011, float3(color.x, color.y, color.z));

    return out;
}

static GraphicsData Box(
    const float3& min,
    const float3& max,
    const float3& color)
{
    GraphicsData out;

    const float3 p000 = float3(min.x, min.y, min.z);
    const float3 p001 = float3(min.x, min.y, max.z);
    const float3 p010 = float3(min.x, max.y, min.z);
    const float3 p011 = float3(min.x, max.y, max.z);

    const float3 p100 = float3(max.x, min.y, min.z);
    const float3 p101 = float3(max.x, min.y, max.z);
    const float3 p110 = float3(max.x, max.y, min.z);
    const float3 p111 = float3(max.x, max.y, max.z);

    // Bottom face
    out.addLine(p000, p100, color);
    out.addLine(p100, p101, color);
    out.addLine(p101, p001, color);
    out.addLine(p001, p000, color);

    // Top face
    out.addLine(p010, p110, color);
    out.addLine(p110, p111, color);
    out.addLine(p111, p011, color);
    out.addLine(p011, p010, color);

    // Vertical edges
    out.addLine(p000, p010, color);
    out.addLine(p100, p110, color);
    out.addLine(p101, p111, color);
    out.addLine(p001, p011, color);

    return out;
}

static GraphicsData Box(
    const aabb& ab,
    const float3& color = Colors::White)
{
    GraphicsData out;

    const float3 p000 = float3(ab.min.x, ab.min.y, ab.min.z);
    const float3 p001 = float3(ab.min.x, ab.min.y, ab.max.z);
    const float3 p010 = float3(ab.min.x, ab.max.y, ab.min.z);
    const float3 p011 = float3(ab.min.x, ab.max.y, ab.max.z);

    const float3 p100 = float3(ab.max.x, ab.min.y, ab.min.z);
    const float3 p101 = float3(ab.max.x, ab.min.y, ab.max.z);
    const float3 p110 = float3(ab.max.x, ab.max.y, ab.min.z);
    const float3 p111 = float3(ab.max.x, ab.max.y, ab.max.z);

    // Bottom face
    out.addLine(p000, p100, color);
    out.addLine(p100, p101, color);
    out.addLine(p101, p001, color);
    out.addLine(p001, p000, color);

    // Top face
    out.addLine(p010, p110, color);
    out.addLine(p110, p111, color);
    out.addLine(p111, p011, color);
    out.addLine(p011, p010, color);

    // Vertical edges
    out.addLine(p000, p010, color);
    out.addLine(p100, p110, color);
    out.addLine(p101, p111, color);
    out.addLine(p001, p011, color);

    return out;
}

static GraphicsData Sphere(
    const float3 center,
    const float radius,
    const float3& color = Colors::White)
{
    GraphicsData out;

    out.addCircle(center, radius, color);

    return out;
}


static GraphicsData Box(
    const obb& box,
    const float3& color = Colors::White)
{
    GraphicsData out;

    const float3 half = box.Size() * 0.5f;

    // Local-space corners, centered around origin
    const float3 l000 = float3(-half.x, -half.y, -half.z);
    const float3 l001 = float3(-half.x, -half.y,  half.z);
    const float3 l010 = float3(-half.x,  half.y, -half.z);
    const float3 l011 = float3(-half.x,  half.y,  half.z);

    const float3 l100 = float3( half.x, -half.y, -half.z);
    const float3 l101 = float3( half.x, -half.y,  half.z);
    const float3 l110 = float3( half.x,  half.y, -half.z);
    const float3 l111 = float3( half.x,  half.y,  half.z);

    const quaternion r = box.Rotation();
    const float3 c = box.Position();

    // Convert local corners to world-space corners
    const float3 p000 = c + r * l000;
    const float3 p001 = c + r * l001;
    const float3 p010 = c + r * l010;
    const float3 p011 = c + r * l011;

    const float3 p100 = c + r * l100;
    const float3 p101 = c + r * l101;
    const float3 p110 = c + r * l110;
    const float3 p111 = c + r * l111;

    // Bottom face
    out.addLine(p000, p100, color);
    out.addLine(p100, p101, color);
    out.addLine(p101, p001, color);
    out.addLine(p001, p000, color);

    // Top face
    out.addLine(p010, p110, color);
    out.addLine(p110, p111, color);
    out.addLine(p111, p011, color);
    out.addLine(p011, p010, color);

    // Vertical edges
    out.addLine(p000, p010, color);
    out.addLine(p100, p110, color);
    out.addLine(p101, p111, color);
    out.addLine(p001, p011, color);

    return out;
}

}
