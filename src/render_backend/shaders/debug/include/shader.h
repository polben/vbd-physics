#pragma once

#include <filesystem>

class Shader
{
public:
    virtual ~Shader() = default;

    virtual std::filesystem::path getVertexShader() const = 0;
    virtual std::filesystem::path getFragmentShader() const = 0;
};