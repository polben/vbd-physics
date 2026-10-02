#pragma once

#include "code_dependency.h"
#include "source_file.h"
#include <vector>

class CppStaticAnalyzer{

public:
    CppStaticAnalyzer();


public:
    CodeDependency ParseDependencies(const std::vector<SourceFile>& sources);

private:
    std::vector<std::string> getClangArgs();

};