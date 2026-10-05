#pragma once


#include "code_dependency.h"
#include "glsl_lexer.h"
#include "source_file.h"
#include <memory>
#include <vector>
class GlslStaticAnalyzer{
public:
    GlslStaticAnalyzer();

    CodeDependency Analyze(const SourceFile& sourceFile, const CodeDependency& cppDependencies);
    std::vector<FunctionDependency> matchFunctionCalls(const std::vector<Token>& tokens);
    std::vector<StructDependency> matchStructs(const std::vector<Token>& tokens, const std::vector<StructDependency>& cppStructDependencies);

private:
    std::unique_ptr<GlslLexer> lexer;
};