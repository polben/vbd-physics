#include "shader_reader.h"

#include <fstream>
#include <iostream>
#include <sstream>

#ifndef PROJECT_ROOT_DIR
#error "PROJECT_ROOT_DIR is not defined. Add it with target_compile_definitions in CMake."
#endif

std::filesystem::path ShaderReader::getProjectRootDirectory()
{
    return std::filesystem::path(PROJECT_ROOT_DIR);
}

std::filesystem::path ShaderReader::getShaderDirectory()
{
    return getProjectRootDirectory()
        / "src"
        / "render_backend"
        / "shaders";
}

bool ShaderReader::readShader(
    const std::filesystem::path& shaderRelativePath,
    std::string& shaderOut
)
{
    const std::filesystem::path fullPath =
        getShaderDirectory() / shaderRelativePath;

    return readTextFile(fullPath, shaderOut);
}

bool ShaderReader::readTextFile(
    const std::filesystem::path& path,
    std::string& textOut
)
{
    std::ifstream file(path);

    if (!file.is_open())
    {
        std::cerr << "Failed to open text file: "
                  << path
                  << '\n';

        return false;
    }

    std::stringstream buffer;
    buffer << file.rdbuf();

    textOut = buffer.str();

    return true;
}