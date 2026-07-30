#pragma once

#include "graphics_data.h"
#include "graphics_primitives.h"
#include "renderer.h"
#include "triangle_shader.h"
#include "scalars_math.h"

#include <vector>

class TriangleRenderer : public Renderer<float3, float3, float3>
{
public:

    using Renderer<float3, float3, float3>::Renderer;

    void clear();

    void addTriangle(
        const float3& a,
        const float3& b,
        const float3& c,
        const float3& color = float3(1.0f, 1.0f, 1.0f)
    );

    void addTriangle(const TriangleData& triangle);

    int getTriangleCount() const;
    bool empty() const;

    void loadGraphicsData(const GraphicsData& data)
    {
        clear();

        for (const TriangleData& triangle : data.triangles)
        {
            addTriangle(triangle);
        }
    }

protected:

    const Shader& getShader() const override;

    bool onInit() override;
    bool onRender(Camera& camera) override;
    void onRelease() override;

private:

    TriangleShader shader;

    std::vector<float3> positions;
    std::vector<float3> normals;
    std::vector<float3> colors;
};