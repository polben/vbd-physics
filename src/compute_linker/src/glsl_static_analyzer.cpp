#include "glsl_static_analyzer.h"
#include "code_dependency.h"
#include "glsl_lexer.h"
#include "glsl_lexer_keywords.h"
#include <memory>
#include <unordered_map>
#include <vector>


GlslStaticAnalyzer::GlslStaticAnalyzer(){
    lexer = std::make_unique<GlslLexer>();

}

CodeDependency GlslStaticAnalyzer::Analyze(const SourceFile& sourceFile, const CodeDependency& cppDependencies){
    const auto& tokens = lexer->Analyze(sourceFile);

    CodeDependency codeDeps;

    const auto& funDeps = matchFunctionCalls(tokens);

    codeDeps.functionDependencies = funDeps;

    const auto& structDeps = matchStructs(tokens, cppDependencies.structDependencies);

    codeDeps.structDependencies = structDeps;

    return codeDeps;
}

std::vector<StructDependency> GlslStaticAnalyzer::matchStructs(const std::vector<Token>& tokens, const std::vector<StructDependency>& cppStructDependencies){
    std::unordered_map<std::string, const StructDependency*> cppStructTypes;

    for (const auto& structDep : cppStructDependencies) {
        cppStructTypes.insert({
            structDep.GetTypeName(),
            &structDep
        });
    }

    // Map guarantees uniqueness by struct type name.
    std::unordered_map<std::string, StructDependency> shaderStructDependencies;

    for (const auto& token : tokens) {
        const auto& tokenType = token.GetType();

        if(tokenType != TokenType::WORD){
            continue;
        }

        auto it = cppStructTypes.find(token.GetValue());

        if (it != cppStructTypes.end()) {
            const StructDependency* dependency = it->second;

            shaderStructDependencies.insert({
                dependency->GetTypeName(),
                *dependency
            });
        }
    }

    // Flatten map into vector.
    std::vector<StructDependency> uniqueShaderStructDependencies;
    uniqueShaderStructDependencies.reserve(
        shaderStructDependencies.size());

    for (const auto& [typeName, dependency] : shaderStructDependencies) {
        uniqueShaderStructDependencies.push_back(dependency);
    }

    return uniqueShaderStructDependencies;

}


std::vector<FunctionDependency>
GlslStaticAnalyzer::matchFunctionCalls(const std::vector<Token>& tokens)
{
    std::vector<FunctionDependency> funs;

    size_t tokenIdx = 0;

    while (tokenIdx < tokens.size()) // todo: grammar, state machine
    {
        const auto& token = tokens[tokenIdx];

        // A function call must start with a WORD followed by '('.
        if (token.GetType() == TokenType::WORD &&
            tokenIdx + 1 < tokens.size())
        {
            const auto& nextToken = tokens[tokenIdx + 1];

            if (nextToken.GetType() == TokenType::KEYCHAR)
            {
                const char c = nextToken.GetValue()[0];

                if (keycharMap.at(c) == KeyChar::L_PARENTHESIS)
                {
                    const std::string functionName = token.GetValue();

                    size_t openParenIdx = tokenIdx + 1;
                    size_t functionTokenIdx = openParenIdx;

                    int bracketCount = 0;

                    // Find the closing ')' belonging to this function.
                    while (functionTokenIdx < tokens.size())
                    {
                        const auto& funToken = tokens[functionTokenIdx];

                        if (funToken.GetType() == TokenType::KEYCHAR)
                        {
                            const char c = funToken.GetValue()[0];

                            if (keycharMap.at(c) ==
                                KeyChar::L_PARENTHESIS)
                            {
                                ++bracketCount;
                            }
                            else if (keycharMap.at(c) ==
                                     KeyChar::R_PARENTHESIS)
                            {
                                --bracketCount;

                                if (bracketCount == 0)
                                {
                                    break;
                                }
                            }
                        }

                        ++functionTokenIdx;
                    }

                    // We found a valid matching ')'.
                    if (functionTokenIdx < tokens.size() &&
                        bracketCount == 0)
                    {
                        FunctionDependency dependency;
                        dependency.SetName(functionName);

                        // Parse parameters.
                        size_t parameterIdx = openParenIdx + 1;
                        int parameterBracketCount = 0;

                        while (parameterIdx < functionTokenIdx)
                        {
                            const auto& parameterToken = tokens[parameterIdx];

                            // A WORD at the top level is a parameter.
                            if ((
                                parameterToken.GetType() == TokenType::WORD || 
                                parameterToken.GetType() == TokenType::NUMBER || 
                                parameterToken.GetType() == TokenType::KEYTYPE) 
                                && parameterBracketCount == 0)
                            {
                                dependency.AddArgument(
                                    "none",
                                    parameterToken.GetValue()
                                );
                            }

                            if (parameterToken.GetType() ==
                                TokenType::KEYCHAR)
                            {
                                const char c = parameterToken.GetValue()[0];

                                if (keycharMap.at(c) ==
                                    KeyChar::L_PARENTHESIS)
                                {
                                    ++parameterBracketCount;
                                }
                                else if (keycharMap.at(c) ==
                                         KeyChar::R_PARENTHESIS)
                                {
                                    --parameterBracketCount;
                                }
                            }

                            ++parameterIdx;
                        }

                        funs.push_back(dependency);

                        // IMPORTANT:
                        // Do not skip to functionTokenIdx.
                        //
                        // We want the outer scanner to see nested
                        // function calls such as:
                        //
                        // TestNested(
                        //     inD,
                        //     TestInner(i, idx),
                        //     i
                        // )
                    }
                }
            }
        }

        ++tokenIdx;
    }

    return funs;
}


