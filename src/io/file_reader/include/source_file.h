#pragma once

#include <filesystem>


class SourceFile{
public:
    SourceFile(const std::filesystem::path path);

    const std::string& GetFilename() const { return filename; }
    const std::string& GetFileContent() const { return contents; }
    const std::filesystem::path& GetFilePath() const { return path; }

private:
    std::string filename;
    std::filesystem::path path;
    std::string contents;
};