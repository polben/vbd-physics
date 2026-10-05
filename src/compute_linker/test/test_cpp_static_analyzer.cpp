#include <filesystem>
#include <memory>
#include <gtest/gtest.h>
#include <unordered_map>
#include <vector>

#include "code_dependency.h"
#include "file_reader.h"
#include "source_file.h"
#include "cpp_static_analyzer.h"


class StaticAnalyzerTest : public ::testing::Test{
public:
    std::unique_ptr<CppStaticAnalyzer> analyzer;

    const std::vector<SourceFile>& GetSources() { return testSources; }
    const std::vector<SourceFile>& GetShaderSources() { return testShaders; }
    
protected:
    void SetUp() override{
        analyzer = std::make_unique<CppStaticAnalyzer>();

        std::filesystem::path testDir = FileReader::ProjectRootDirectory() / "src" / "compute_linker" / "test" / "test_source_files";
        std::filesystem::path testDirInclude = testDir / "include";
        std::filesystem::path testDirCpp = testDir / "src";
        std::filesystem::path testShaderDir = testDir / "shaders";

        const auto& includeFiles = FileReader::GetSourceFiles(testDirInclude, SourceReadMode::ALL);
        const auto& cppFiles = FileReader::GetSourceFiles(testDirCpp, SourceReadMode::ALL);
        
        testSources.insert(testSources.end(), includeFiles.begin(), includeFiles.end());
        testSources.insert(testSources.end(), cppFiles.begin(), cppFiles.end());
        
        testShaders = FileReader::GetSourceFiles(testShaderDir, SourceReadMode::ALL);
    }   

    void TearDown() override{
        

    }

private:
    std::vector<SourceFile> testSources;
    std::vector<SourceFile> testShaders;

};

TEST_F(StaticAnalyzerTest, TestCanOpenFolder){

    ASSERT_TRUE(GetSources().size() > 0);

    bool opensStructDefinitions = false;
    bool opensOperatorDefinitions = false;
    bool opensFunctionDefinitions = false;

    for(const auto& srcFile : GetSources()){
        if(srcFile.GetFilename() == "struct_definitions.h"){
            opensStructDefinitions = true;
            continue;
        }

        if(srcFile.GetFilename() == "function_definitions.h"){
            opensFunctionDefinitions = true;
            continue;
        }

        if(srcFile.GetFilename() == "operator_definitions.h"){
            opensOperatorDefinitions = true;
            continue;
        }
    }
    ASSERT_TRUE(opensStructDefinitions);
    ASSERT_TRUE(opensFunctionDefinitions);
    ASSERT_TRUE(opensOperatorDefinitions);

    const auto& sources = FileReader::GetSourceFiles(FileReader::SharedMathDirectory(), IGNORE_TESTS);

    ASSERT_GT(sources.size(), 0);
}

TEST_F(StaticAnalyzerTest, TestCanParseSharedMathFolder){


    const auto& sharedMathSources = FileReader::GetSourceFiles(FileReader::SharedMathDirectory(), IGNORE_TESTS);

    CodeDependency deps = analyzer->ParseDependencies(sharedMathSources);

    bool findsDvec3 = false;

    for(const auto& structDep : deps.structDependencies){
        if(structDep.GetTypeName() == "dvec3"){
            findsDvec3 = true;
            break;
        }
    }

    ASSERT_TRUE(findsDvec3);
}

TEST_F(StaticAnalyzerTest, TestSimpleStructs){
    CodeDependency codeDeps = analyzer->ParseDependencies(GetSources());
    const auto& structs = codeDeps.structDependencies;
    
    ASSERT_GT(structs.size(), 0);

    const StructDependency* simpleStruct = nullptr;

    for(const auto& structDep : structs){
        if(structDep.GetTypeName() == "SimpleStruct"){
            simpleStruct = &structDep;
            continue;
        }

    }

    ASSERT_NE(simpleStruct, nullptr);
    ASSERT_EQ(simpleStruct->GetTypeName(), "SimpleStruct");
    
    const auto& fields = simpleStruct->GetFields();

    ASSERT_EQ(fields.size(), 3);


    ASSERT_EQ(fields[0].varType, "dvec3");
    ASSERT_EQ(fields[0].varName, "a");

    ASSERT_EQ(fields[1].varType, "double");
    ASSERT_EQ(fields[1].varName, "b");

    ASSERT_EQ(fields[2].varType, "DummyStruct");
    ASSERT_EQ(fields[2].varName, "ds");
}

TEST_F(StaticAnalyzerTest, TestFunctions){
    CodeDependency codeDeps = analyzer->ParseDependencies(GetSources());
    const auto& functions = codeDeps.functionDependencies;
    

    std::unordered_map<std::string, bool> functionsExpectedToBePresent = {
        {"SimpleStaticVoid", false},
        {"FunClass", false},
        {"SimpleInt", false},
        {"SimpleVoid", false},
        {"freeFunction", false}
    };

    const FunctionDependency* simpleIntFunction;

    for (const auto& fun : functions) {
        const auto& name = fun.GetFunctionName();

        auto it = functionsExpectedToBePresent.find(name);

        if(it != functionsExpectedToBePresent.end()){
            it->second = true;

            if(fun.GetName() == "SimpleInt"){
                simpleIntFunction = &fun;
            }
        }
    }

    for (const auto& [name, found] : functionsExpectedToBePresent) {
        ASSERT_TRUE(found)
            << "Expected function was not found: " << name;
    }

    ASSERT_NE(simpleIntFunction, nullptr);


    const auto& body = simpleIntFunction->GetBody();

    ASSERT_TRUE(body.find("return 0;") != std::string::npos);
}

TEST_F(StaticAnalyzerTest, FindsGravityDerivative){
    CodeDependency codeDeps = analyzer->ParseDependencies(FileReader::GetSourceFiles(FileReader::SharedMathDirectory()));

    const auto& functions = codeDeps.functionDependencies;

    bool found = false;
    for(const auto& fun : functions){
        if(fun.GetName() == "gravity_derivative"){
            found = true;
            break;
        }
    }

    ASSERT_TRUE(found) << "Gravity derivative shared function not found";
    
}