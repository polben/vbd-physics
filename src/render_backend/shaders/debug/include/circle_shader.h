#pragma once

#include "shader.h"

class CircleShader : public Shader
{
public:
    std::filesystem::path getVertexShader() const override
    {
        return "circle.vert";
    }

    std::filesystem::path getFragmentShader() const override
    {
        return "circle.frag";
    }
};