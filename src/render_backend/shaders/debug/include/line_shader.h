#pragma once

#include "shader.h"

#include <filesystem>

class LineShader : public Shader
{
public:
    std::filesystem::path getVertexShader() const override
    {
        return "line.vert";
    }

    std::filesystem::path getFragmentShader() const override
    {
        return "line.frag";
    }
};