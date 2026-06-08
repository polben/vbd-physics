#pragma once

#include "shader.h"

#include <filesystem>

class MeshShader : public Shader
{
public:
    std::filesystem::path getVertexShaderPath() const override
    {
        return std::filesystem::path("debug") / "mesh" / "mesh.vert";
    }

    std::filesystem::path getFragmentShaderPath() const override
    {
        return std::filesystem::path("debug") / "mesh" / "mesh.frag";
    }
};