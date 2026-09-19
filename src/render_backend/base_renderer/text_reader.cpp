#include "text_reader.h"

#include <fstream>
#include <iostream>
#include <sstream>
#include <array>

#ifndef PROJECT_ROOT_DIR
#error "PROJECT_ROOT_DIR is not defined. Add it with target_compile_definitions in CMake."
#endif

std::filesystem::path TextReader::getProjectRootDirectory()
{
    return std::filesystem::path(PROJECT_ROOT_DIR);
}

std::filesystem::path TextReader::getRenderShaderDirectory()
{
    return getProjectRootDirectory()
        / "src"
        / "render_backend"
        / "shaders";
}

std::filesystem::path TextReader::getComputeShaderDirectory()
{
    return getProjectRootDirectory()
        / "src"
        / "compute_backend"
        / "shaders";
}

std::filesystem::path TextReader::getSharedMathDirectory()
{
    return getProjectRootDirectory()
        / "src"
        / "compute_backend"
        / "shared_math";
}

bool TextReader::readTextFile(
    const std::filesystem::path& fileName,
    std::string& shaderOut)
{
    const std::array<std::filesystem::path, 3> shaderDirectories =
    {
        getRenderShaderDirectory(),
        getComputeShaderDirectory(),
        getSharedMathDirectory(),
    };

    for (const auto& dir : shaderDirectories)
    {
        if (!std::filesystem::exists(dir))
            continue;

        for (const auto& entry :
             std::filesystem::recursive_directory_iterator(dir))
        {
            if (!entry.is_regular_file())
                continue;

            if (entry.path().filename() == fileName.filename())
            {
                return readFile(entry.path(), shaderOut);
            }
        }
    }

    std::cerr << "File not found: " << fileName << '\n';
    return false;
}

bool TextReader::readFile(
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