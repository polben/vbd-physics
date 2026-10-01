#include "file_reader.h"

#include <fstream>
#include <iostream>
#include <sstream>
#include <array>
#include "source_file.h"


#ifndef PROJECT_ROOT_DIR
#error "PROJECT_ROOT_DIR is not defined. Add it with target_compile_definitions in CMake."
#endif

std::filesystem::path FileReader::getProjectRootDirectory()
{
    return std::filesystem::path(PROJECT_ROOT_DIR);
}

std::filesystem::path FileReader::getRenderShaderDirectory()
{
    return getProjectRootDirectory()
        / "src"
        / "render_backend"
        / "shaders";
}

std::filesystem::path FileReader::getComputeShaderDirectory()
{
    return getProjectRootDirectory()
        / "src"
        / "compute_backend"
        / "shaders";
}

std::filesystem::path FileReader::getSharedMathDirectory()
{
    return getProjectRootDirectory()
        / "src"
        / "compute_backend"
        / "shared_math";
}

std::filesystem::path FileReader::getFileReaderTestDirectory()
{
    return getProjectRootDirectory()
        / "src"
        / "io"
        / "file_reader"
        / "test";
}

bool FileReader::readTextFile(
    const std::filesystem::path& fileName,
    std::string& shaderOut)
{
    // First, try the path exactly as provided.
    if (std::filesystem::is_regular_file(fileName))
    {
        return readFile(fileName, shaderOut);
    }

    
    const std::array<std::filesystem::path, 4> shaderDirectories =
    {
        getRenderShaderDirectory(),
        getComputeShaderDirectory(),
        getSharedMathDirectory(),
        getFileReaderTestDirectory(),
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



bool FileReader::readFile(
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

std::vector<SourceFile> FileReader::GetSourceFiles(const std::filesystem::path& folderPath, SourceReadMode readMode){
    std::vector<SourceFile> sources;

    for (const auto& entry : std::filesystem::recursive_directory_iterator(folderPath))
    {
        if (!entry.is_regular_file()){
            continue;
        }

        if(!shouldStoreFile(entry.path(), readMode)){
            continue;
        }

        sources.push_back(SourceFile(entry.path()));
    }

    return sources;
}

bool FileReader::shouldStoreFile(const std::filesystem::path& path, const SourceReadMode& readMode){

    switch (readMode) {
        case SourceReadMode::IGNORE_TESTS:
            if(path.string().find("test") != std::string::npos){
                return false;
            }
            break;
        case SourceReadMode::ALL:
            return true;
        default:
            return true;
    }


    return true;
}
