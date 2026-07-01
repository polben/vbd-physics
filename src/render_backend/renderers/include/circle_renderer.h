#pragma once

#include "renderer.h"
#include "circle_shader.h"
#include "scalars_math.h"

#include <vector>

class CircleRenderer : public Renderer<float3, float4>
{
public:
    using Renderer<float3, float4>::Renderer;

    void clear();

    void addCircle(
        const float3& position,
        float radius,
        const float3& color
    );

    void addCircles(
        const std::vector<float3>& circlePositions,
        const std::vector<float4>& circleData
    );

    int getCircleCount() const;
    bool empty() const;

protected:
    const Shader& getShader() const override;

    bool onInit() override;
    bool onRender(Camera& camera) override;
    void onRelease() override;

private:
    CircleShader shader;

    std::vector<float3> positions;

    /*
        x = radius
        y = color.r
        z = color.g
        w = color.b
    */
    std::vector<float4> circleData;
};