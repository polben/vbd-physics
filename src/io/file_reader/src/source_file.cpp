#include "source_file.h"
#include "file_reader.h"

SourceFile::SourceFile(const std::filesystem::path path){
    FileReader::readTextFile(path, contents);
    filename = path.filename();
    this->path = path;
}