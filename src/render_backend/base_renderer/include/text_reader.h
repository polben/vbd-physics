#pragma once

#include <filesystem>
#include <string>

class TextReader
{
public:
    static bool readTextFile(
        const std::filesystem::path& fileName,
        std::string& shaderOut
    );

private:
    static bool readFile(
        const std::filesystem::path& path,
        std::string& textOut
    );

    static std::filesystem::path getProjectRootDirectory();
    static std::filesystem::path getRenderShaderDirectory();
    static std::filesystem::path getComputeShaderDirectory();
    static std::filesystem::path getSharedMathDirectory();
};