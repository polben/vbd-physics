#include "source_file.h"
#include "file_reader.h"
#include <string>

SourceFile::SourceFile(const std::filesystem::path path){
    FileReader::readTextFile(path, contents);
    filename = path.filename();
    this->path = path;
}

SourceFile::SourceFile(){

}

void SourceFile::SetContentMemory(const std::string& codeString){
    this->contents = codeString;
}
