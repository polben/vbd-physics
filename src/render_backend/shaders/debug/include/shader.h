#pragma once

#include <filesystem>

class Shader
{
public:
    virtual ~Shader() = default;

    virtual std::filesystem::path getVertexShaderPath() const = 0;
    virtual std::filesystem::path getFragmentShaderPath() const = 0;
};