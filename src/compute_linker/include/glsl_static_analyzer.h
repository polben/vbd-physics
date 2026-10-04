#pragma once


#include "code_dependency.h"
#include "glsl_lexer.h"
#include "source_file.h"
#include <memory>
#include <vector>
class GlslStaticAnalyzer{
public:
    GlslStaticAnalyzer();

    CodeDependency Analyze(const SourceFile& sourceFile);
    std::vector<FunctionDependency> matchFunctionCalls(const std::vector<Token>& tokens);

private:
    std::unique_ptr<GlslLexer> lexer;
};