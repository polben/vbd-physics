#pragma once

#include "renderer.h"
#include "line_shader.h"
#include "scalars_math.h"

#include <vector>

class GridRenderer : public Renderer<float3, float3>
{
public:

    // inheriting constructor
    using Renderer<float3, float3>::Renderer;

protected:
    const Shader& getShader() const override;

    bool onInit() override;
    bool onRender(Camera& camera) override;
    void onRelease() override;

private:
    void buildGrid();

private:
    LineShader shader;

    std::vector<float3> positions;
    std::vector<float3> colors;
};