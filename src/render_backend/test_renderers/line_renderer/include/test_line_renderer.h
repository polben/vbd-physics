#pragma once

#include "renderer.h"
#include "line_shader.h"
#include "scalars_math.h"

#include <vector>

class TestLineRenderer : public Renderer<float3, float3>
{
public:
    TestLineRenderer() = default;

protected:
    const Shader& getShader() const override;

    bool onInit() override;
    bool onRender(Camera& camera) override;
    void onRelease() override;

private:
    LineShader shader;

    std::vector<float3> positions;
    std::vector<float3> colors;
};