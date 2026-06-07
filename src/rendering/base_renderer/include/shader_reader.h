#pragma once

#include <filesystem>
#include <string>

class ShaderReader
{
public:
    static bool readShader(
        const std::filesystem::path& shaderRelativePath,
        std::string& shaderOut
    );

    static bool readTextFile(
        const std::filesystem::path& path,
        std::string& textOut
    );

    static std::filesystem::path getProjectRootDirectory();
    static std::filesystem::path getShaderDirectory();
};