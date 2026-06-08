#pragma once

#include "renderer.h"
#include "line_shader.h"
#include "scalars_math.h"

#include <vector>

class LineRenderer : public Renderer<float3, float3>
{
public:
    LineRenderer() = default;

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