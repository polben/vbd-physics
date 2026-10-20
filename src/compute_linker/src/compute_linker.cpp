#include "compute_linker.h"

#include "code_dependency.h"
#include "cpp_static_analyzer.h"
#include "file_reader.h"
#include "glsl_lexer.h"
#include "glsl_static_analyzer.h"
#include <algorithm>
#include <unordered_set>
#include "logging.h"
#include "source_file.h"

#include <memory>
#include <string>
#include <vector>


ComputeLinker::ComputeLinker()
{
    cppStaticAnalyzer = std::make_unique<CppStaticAnalyzer>();
    glslStaticAnalyzer = std::make_unique<GlslStaticAnalyzer>();
    lexer = std::make_unique<GlslLexer>();

    sharedMathCodeDependencies =
        cppStaticAnalyzer->ParseDependencies(
            FileReader::GetSourceFiles(
                FileReader::SharedMathDirectory()
            )
        );
}


CodeDependency ComputeLinker::SearchDependencies(std::string& shaderCode)
{
    SourceFile source;
    source.SetContentMemory(shaderCode);

    const auto& cppDependencies =
        sharedMathCodeDependencies;

    auto shaderDependencies =
        glslStaticAnalyzer->Analyze(source, cppDependencies);

    


    // ------------------------------------------------------------
    // Find all shared-math functions used by the shader,
    // including recursively nested function dependencies.
    // ------------------------------------------------------------

    std::vector<FunctionDependency> shaderFunctionDependencies;
    std::vector<FunctionDependency> pendingDependencies =
        shaderDependencies.functionDependencies;

    // Track functions we've already processed to avoid duplicates
    // and infinite loops caused by recursive function calls.
    auto makeFunctionKey = [](const FunctionDependency& function)
    {
        return function.GetFunctionName() + "#" +
            std::to_string(function.GetArguments().size());
    };

    std::unordered_set<std::string> processedFunctions;
    std::unordered_set<std::string> addedFunctions;

    for (std::size_t i = 0; i < pendingDependencies.size(); ++i)
    {
        // Copy the current dependency because pendingDependencies
        // may grow while discovering nested dependencies.
        const FunctionDependency functionCall = pendingDependencies[i];

        const std::string shaderName = functionCall.GetName();
        const std::size_t argumentCount =
            functionCall.GetArguments().size();

        // Find the corresponding shared-math function.
        const FunctionDependency* cppFunction = nullptr;

        for (const auto& candidate :
            cppDependencies.functionDependencies)
        {
            if (candidate.GetFunctionName() != shaderName)
                continue;

            if (candidate.GetArguments().size() != argumentCount)
                continue;

            cppFunction = &candidate;
            break;
        }

        // This isn't a shared-math function.
        // For example, it might be a GLSL built-in.
        if (cppFunction == nullptr){
            continue;
        }

        const std::string functionKey = makeFunctionKey(*cppFunction);

        // Add the resolved function to the final dependency list.
        if (addedFunctions.insert(functionKey).second)
        {
            shaderFunctionDependencies.push_back(*cppFunction);
        }

        // Already analyzed this function's body.
        if (!processedFunctions.insert(functionKey).second)
            continue;

        // Analyze the body to discover nested function calls.
        SourceFile tmpSrc;
        tmpSrc.SetContentMemory(cppFunction->GetBody());

        const auto& tokens = lexer->Analyze(tmpSrc);
        const auto nestedDependencies =
            glslStaticAnalyzer->matchFunctionCalls(tokens);

        // Append nested calls to the worklist.
        // Newly appended dependencies will also be processed.
        for (const auto& nestedDependency : nestedDependencies)
        {
            pendingDependencies.push_back(nestedDependency);
        }
    }

    // todo: importnat: hack to proper dependency order. consider a graph instead
    std::reverse(
        shaderFunctionDependencies.begin(),
        shaderFunctionDependencies.end()
    );


    // ------------------------------------------------------------
    // Find structs required by those functions
    // ------------------------------------------------------------

    std::vector<StructDependency> shaderStructDependencies;

    auto addStructDependency =
        [&](const std::string& typeName)
    {
        // GLSL built-in types such as:
        // float, double, vec3, dvec3, mat3, dmat3, ...
        if(keytypeMap.find(typeName) != keytypeMap.end())
             return;



        // Already added.
        for(const auto& dependency : shaderStructDependencies){
            if(dependency.GetTypeName() == typeName)
                return;
        }


        // Find the corresponding shared-math struct.
        for(const auto& dependency : cppDependencies.structDependencies){

            if(dependency.GetTypeName() == typeName){
                shaderStructDependencies.push_back(dependency);
                return;
            }
        }
    };


    for(const auto& functionDependency : shaderFunctionDependencies){

        // Function return type.
        addStructDependency(
            functionDependency.GetReturnType().varType
        );


        // Function argument types.
        for(const auto& argument : functionDependency.GetArguments()){
            addStructDependency(argument.varType);
        }
    }

    for(const auto& independentDependencies : shaderDependencies.structDependencies){
        addStructDependency(independentDependencies.GetTypeName());
    }


    CodeDependency dependencies;
    dependencies.functionDependencies = shaderFunctionDependencies;
    dependencies.structDependencies = shaderStructDependencies;

    return dependencies;
}

bool ComputeLinker::LinkShader(
    std::string* shaderCode,
    const CodeDependency* codeDependencies)
{
    // todo: std::abs and others, outerProduct and opengl-like functions in shared math and handle here
    if(shaderCode == nullptr || codeDependencies == nullptr)
        return false;


    // ------------------------------------------------------------
    // Find #version
    // ------------------------------------------------------------

    const std::size_t versionPos =
        shaderCode->find("#version");

    if(versionPos == std::string::npos)
        return false;


    // Find the end of the #version line.
    const std::size_t versionEnd =
        shaderCode->find('\n', versionPos);

    if(versionEnd == std::string::npos)
        return false;


    // ------------------------------------------------------------
    // Build struct code
    // ------------------------------------------------------------

    std::string structCode;

    for(const auto& structDependency :
        codeDependencies->structDependencies)
    {
        structCode += structDependency.GlslCode();
    }


    // Insert structs after #version line.
    if(!structCode.empty())
    {
        shaderCode->insert(
            versionEnd + 1,
            "\n" + structCode
        );
    }


    // ------------------------------------------------------------
    // Find void main
    // ------------------------------------------------------------

    const std::size_t mainPos =
        shaderCode->find("void main");

    if(mainPos == std::string::npos)
        return false;


    // ------------------------------------------------------------
    // Build function code
    // ------------------------------------------------------------

    std::string functionCode;

    for(const auto& functionDependency :
        codeDependencies->functionDependencies)
    {
        functionCode += functionDependency.GlslCode();
    }


    // Insert functions immediately before main.
    if(!functionCode.empty())
    {
        shaderCode->insert(
            mainPos,
            functionCode
        );
    }


    return true;
}

