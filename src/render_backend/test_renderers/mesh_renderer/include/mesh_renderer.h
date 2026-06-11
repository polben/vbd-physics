#pragma once

#include "renderer.h"
#include "mesh_shader.h"
#include "scalars_math.h"

#include <vector>

class MeshRenderer : public Renderer<float3, float3>
{
public:
    MeshRenderer() = default;

protected:
    const Shader& getShader() const override;

    bool onInit() override;
    bool onRender(Camera& camera) override;
    void onRelease() override;

private:
    MeshShader shader;

    std::vector<float3> positions;
    std::vector<float3> colors;
};