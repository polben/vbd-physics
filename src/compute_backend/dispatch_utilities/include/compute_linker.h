#pragma once

#include "function_tokenizer.h"
#include <memory>
#include <string>

class ComputeLinker{
public:
    ComputeLinker();

    bool RefLink(std::string& shaderCode);

private:
    std::unique_ptr<FunctionTokenizer> tokenizer;
    const std::string OPENGL_VERSION = "#version";

};