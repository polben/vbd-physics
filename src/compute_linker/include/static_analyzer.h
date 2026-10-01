#pragma once

#include "code_dependency.h"
#include "source_file.h"
#include <vector>

class StaticAnalyzer{

public:
    StaticAnalyzer();


public:
    CodeDependency ParseDependencies(const std::vector<SourceFile>& sources);

private:
    std::vector<std::string> getClangArgs();

};