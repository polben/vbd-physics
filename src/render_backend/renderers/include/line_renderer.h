#pragma once

#include "renderer.h"
#include "line_shader.h"
#include "scalars_math.h"

#include <vector>

class LineRenderer : public Renderer<float3, float3>
{
public:
    using Renderer<float3, float3>::Renderer;

    void clear();

    void addLine(
        const float3& a,
        const float3& b,
        const float3& color
    );

    void addLine(
        const float3& a,
        const float3& b,
        const float3& colorA,
        const float3& colorB
    );

    void addLines(
        const std::vector<float3>& linePositions,
        const std::vector<float3>& lineColors
    );

    int getLineCount() const;
    int getVertexCount() const;
    bool empty() const;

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