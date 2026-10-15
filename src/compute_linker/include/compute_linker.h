#pragma once

#include "code_dependency.h"
#include "cpp_static_analyzer.h"
#include "glsl_static_analyzer.h"
#include <memory>
#include <string>

class ComputeLinker{
public:
    ComputeLinker();

    [[nodiscard]]
    CodeDependency SearchDependencies(std::string& shaderCode);
    bool LinkShader(std::string* shaderCode, const CodeDependency* codeDependencies);

    const CodeDependency& GetLoadedSharedMathDependencies() const { return sharedMathCodeDependencies; }
private:
    

private:
    std::unique_ptr<CppStaticAnalyzer> cppStaticAnalyzer;
    std::unique_ptr<GlslStaticAnalyzer> glslStaticAnalyzer;
    std::unique_ptr<GlslLexer> lexer;

    CodeDependency sharedMathCodeDependencies;
};