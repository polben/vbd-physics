#pragma once

#include "shader.h"

class CircleShader : public Shader
{
public:
    std::filesystem::path getVertexShaderPath() const override
    {
        return std::filesystem::path("debug") / "circle" / "circle.vert";
    }

    std::filesystem::path getFragmentShaderPath() const override
    {
        return std::filesystem::path("debug") / "circle" / "circle.frag";
    }
};