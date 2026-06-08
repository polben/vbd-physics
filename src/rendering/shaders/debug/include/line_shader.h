#pragma once

#include "shader.h"

#include <filesystem>

class LineShader : public Shader
{
public:
    std::filesystem::path getVertexShaderPath() const override
    {
        return std::filesystem::path("debug") / "line" / "line.vert";
    }

    std::filesystem::path getFragmentShaderPath() const override
    {
        return std::filesystem::path("debug") / "line" / "line.frag";
    }
};