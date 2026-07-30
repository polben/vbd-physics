#pragma once

#include "shader.h"

class TriangleShader : public Shader
{
public:
    std::filesystem::path getVertexShader() const override
    {
        return "triangle.vert";
    }

    std::filesystem::path getFragmentShader() const override
    {
        return "triangle.frag";
    }
};