#include "compute_linker.h"

#include "code_dependency.h"
#include "cpp_static_analyzer.h"
#include "file_reader.h"
#include "glsl_static_analyzer.h"
#include "source_file.h"

#include <memory>
#include <string>
#include <vector>


ComputeLinker::ComputeLinker()
{
    cppStaticAnalyzer = std::make_unique<CppStaticAnalyzer>();
    glslStaticAnalyzer = std::make_unique<GlslStaticAnalyzer>();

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

    const auto& shaderDependencies =
        glslStaticAnalyzer->Analyze(source, cppDependencies);

    


    // ------------------------------------------------------------
    // Find shared-math functions used by the shader
    // ------------------------------------------------------------

    std::vector<FunctionDependency> shaderFunctionDependencies;

    for(const auto& shaderFunction : shaderDependencies.functionDependencies){

        const std::string& shaderName =
            shaderFunction.GetName();

        const std::size_t shaderArgumentCount =
            shaderFunction.GetArguments().size();

        for(const auto& cppFunction : cppDependencies.functionDependencies){

            if(cppFunction.GetFunctionName() != shaderName)
                continue;

            if(cppFunction.GetArguments().size() != shaderArgumentCount)
                continue;


            // Avoid duplicates.
            bool alreadyAdded = false;

            for(const auto& dependency : shaderFunctionDependencies){
                if(dependency.GetFunctionName() == cppFunction.GetFunctionName()
                    && dependency.GetArguments().size() == cppFunction.GetArguments().size()){
                    alreadyAdded = true;
                    break;
                }
            }

            if(!alreadyAdded){
                shaderFunctionDependencies.push_back(cppFunction);
            }
        }
    }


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

