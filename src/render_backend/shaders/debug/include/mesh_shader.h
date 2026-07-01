#pragma once

#include "shader.h"

#include <filesystem>

class MeshShader : public Shader
{
public:
    std::filesystem::path getVertexShader() const override
    {
        return "mesh.vert";
    }

    std::filesystem::path getFragmentShader() const override
    {
        return "mesh.frag";
    }
};