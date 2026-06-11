#pragma once

#include "renderer.h"
#include "circle_shader.h"
#include "scalars_math.h"

#include <vector>

class CircleRenderer : public Renderer<float3, float4>
{
public:
    CircleRenderer() = default;

protected:
    const Shader& getShader() const override;

    bool onInit() override;
    bool onRender(Camera& camera) override;
    void onRelease() override;

private:
    CircleShader shader;

    /*
        SSBO 0:
            xyz = world position
    */
    std::vector<float3> positions;

    /*
        SSBO 1:
            x = radius
            y = color.r
            z = color.g
            w = color.b
    */
    std::vector<float4> circleData;
};