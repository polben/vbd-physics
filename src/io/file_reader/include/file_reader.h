#pragma once

#include <filesystem>
#include <string>
#include <vector>

class SourceFile;


enum SourceReadMode{
    ALL = 0,
    IGNORE_TESTS = 1,
};

class FileReader
{
public:
    static bool readTextFile(
        const std::filesystem::path& fileName,
        std::string& shaderOut
    );

    static std::vector<SourceFile> GetSourceFiles(const std::filesystem::path& folderPath, SourceReadMode readMode = IGNORE_TESTS);


    static std::filesystem::path ProjectRootDirectory() { return getProjectRootDirectory(); }
    static std::filesystem::path SharedMathDirectory() { return getSharedMathDirectory(); }
private:
    static bool readFile(
        const std::filesystem::path& path,
        std::string& textOut
    );

    static std::filesystem::path getProjectRootDirectory();
    static std::filesystem::path getRenderShaderDirectory();
    static std::filesystem::path getComputeShaderDirectory();
    static std::filesystem::path getSharedMathDirectory();

    static std::filesystem::path getFileReaderTestDirectory();

private:
    static bool shouldStoreFile(const std::filesystem::path& path, const SourceReadMode& readMode);

};