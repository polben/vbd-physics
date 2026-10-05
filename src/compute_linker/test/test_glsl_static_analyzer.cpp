#include "code_dependency.h"
#include "cpp_static_analyzer.h"
#include "glsl_static_analyzer.h"

#include <gtest/gtest.h>
#include <filesystem>

#include "source_file.h"
#include "file_reader.h"

class GlslStaticAnalyzerTest : public ::testing::Test{
public:
    std::unique_ptr<GlslStaticAnalyzer> analyzer;
    std::unique_ptr<CppStaticAnalyzer> cppAnalyzer;

    const std::vector<SourceFile>& GetShaderSources() { return testShaders; }
    const CodeDependency& GetCppDependencies() { return cppCodeDependencies; }
    
protected:
    void SetUp() override{
        analyzer = std::make_unique<GlslStaticAnalyzer>();
        cppAnalyzer = std::make_unique<CppStaticAnalyzer>();

        std::filesystem::path testDir = FileReader::ProjectRootDirectory() / "src" / "compute_linker" / "test" / "test_source_files";
        std::filesystem::path testShaderDir = testDir / "shaders";

        testShaders = FileReader::GetSourceFiles(testShaderDir, SourceReadMode::ALL);
        cppCodeDependencies = cppAnalyzer->ParseDependencies(FileReader::GetSourceFiles(FileReader::SharedMathDirectory()));
    }   

    void TearDown() override{
        

    }

private:
    std::vector<SourceFile> testShaders;
    CodeDependency cppCodeDependencies;
    
};

TEST_F(GlslStaticAnalyzerTest, TestNumericArguments){
    SourceFile src;

    src.SetContentMemory(R"(
        
        #version 430

        void main()
        {
            uint idx = gl_GlobalInvocationID.x;

            if(idx >= numElements)
            {
                return;
            }

            randomtype = testfunctioncall(0, 0, 0);
        }

    )");

    CodeDependency deps = analyzer->Analyze(src, GetCppDependencies());

    const auto& functions = deps.functionDependencies;

    ASSERT_EQ(functions.size(), 1);
    ASSERT_EQ(functions[0].GetName(), "testfunctioncall");
    ASSERT_EQ(functions[0].GetArguments().size(), 3);
};

TEST_F(GlslStaticAnalyzerTest, TestNestedArguments){
    SourceFile src;

    src.SetContentMemory(R"(
        
        #version 430

        void main()
        {
            uint idx = gl_GlobalInvocationID.x;

            if(idx >= numElements)
            {
                return;
            }

            randomtype = testfunctioncall(fun2(0, 0), 0, 0);
        }

    )");

    CodeDependency deps = analyzer->Analyze(src, GetCppDependencies());

    const auto& functions = deps.functionDependencies;

    ASSERT_EQ(functions.size(), 2);
    ASSERT_EQ(functions[0].GetName(), "testfunctioncall");
    ASSERT_EQ(functions[0].GetArguments().size(), 3);

    ASSERT_EQ(functions[1].GetName(), "fun2");
    ASSERT_EQ(functions[1].GetArguments().size(), 2);
};

TEST_F(GlslStaticAnalyzerTest, TestNestedKeytype){
    SourceFile src;

    src.SetContentMemory(R"(
        
        #version 430

        void main()
        {
            uint idx = gl_GlobalInvocationID.x;

            if(idx >= numElements)
            {
                return;
            }

            randomtype = nestedWithDvec3(dvec3(0), 0, 0);
        }

    )");

    CodeDependency deps = analyzer->Analyze(src, GetCppDependencies());

    const auto& functions = deps.functionDependencies;

    ASSERT_EQ(functions.size(), 1);
    ASSERT_EQ(functions[0].GetName(), "nestedWithDvec3");
    ASSERT_EQ(functions[0].GetArguments().size(), 3);
};

TEST_F(GlslStaticAnalyzerTest, FunctionCalls)
{
    SourceFile src;

    src.SetContentMemory(R"(
        
        #version 430

        layout(local_size_x = 64) in;

        uniform uint numElements;

        layout(std430, binding = 0) buffer VecIn
        {
            dvec3 din[];
        };

        layout(std430, binding = 1) buffer VecOut
        {
            dvec3 dout[];
        };

        void main()
        {
            uint idx = gl_GlobalInvocationID.x;

            if(idx >= numElements)
            {
                return;
            }

            dvec3 inD = din[idx];
            double i = double(idx);

            dvec3 o = TestTokenDvec3(inD, i);

            // Nested function call.
            dvec3 nested = TestNested(inD, TestInner(i, idx), i);

            // No arguments.
            TestNoArguments();

            // Should NOT be recognized as a function call.
            dvec3 incorrect = inD + i;

            dout[idx] = o;
        }

    )");

    CodeDependency deps = analyzer->Analyze(src, GetCppDependencies());


    ASSERT_EQ(deps.functionDependencies.size(), 4);

    FunctionDependency* testTokenDvec3Dependency = &deps.functionDependencies[0];


    ASSERT_EQ(testTokenDvec3Dependency->GetName(), "TestTokenDvec3");
    ASSERT_EQ(testTokenDvec3Dependency->GetArguments().size(), 2);
    ASSERT_EQ(testTokenDvec3Dependency->GetArguments()[0].varType, "none");
    ASSERT_EQ(testTokenDvec3Dependency->GetArguments()[0].varName, "inD");
    ASSERT_EQ(testTokenDvec3Dependency->GetArguments()[1].varType, "none");
    ASSERT_EQ(testTokenDvec3Dependency->GetArguments()[1].varName, "i");

    FunctionDependency* nestedFunction = &deps.functionDependencies[1];

    ASSERT_EQ(nestedFunction->GetName(), "TestNested");
    ASSERT_EQ(nestedFunction->GetArguments().size(), 3);

    FunctionDependency* innerNestedFunction = &deps.functionDependencies[2];

    ASSERT_EQ(innerNestedFunction->GetName(), "TestInner");
    ASSERT_EQ(innerNestedFunction->GetArguments().size(), 2);

    FunctionDependency* noArgumentsFunction = &deps.functionDependencies[3];

    ASSERT_EQ(noArgumentsFunction->GetName(), "TestNoArguments");
    ASSERT_EQ(noArgumentsFunction->GetArguments().size(), 0);


}

TEST_F(GlslStaticAnalyzerTest, TestUnderscoreFunctionCall){
    SourceFile src;

    src.SetContentMemory(R"(
        
        #version 430

        layout(local_size_x = 64) in;

        uniform uint numElements;

        layout(std430, binding = 0) buffer VecIn
        {
            dvec3 din[];
        };

        void main()
        {
            uint idx = gl_GlobalInvocationID.x;

            if(idx >= numElements)
            {
                return;
            }

            dmat3 hessian = ground_field_hessian(dvec3(0), 0, 0);
            dmat3 hessian2 = random_underscore_function(dvec3(0), 0, 0);
        }

    )");

    CodeDependency deps = analyzer->Analyze(src, GetCppDependencies());


    ASSERT_EQ(deps.functionDependencies.size(), 2);

    FunctionDependency* function1 = &deps.functionDependencies[0];
    FunctionDependency* function2 = &deps.functionDependencies[1];

    ASSERT_EQ(function1->GetFunctionName(), "ground_field_hessian");
    ASSERT_EQ(function2->GetFunctionName(), "random_underscore_function");

    ASSERT_EQ(function1->GetArguments().size(), 3);
    ASSERT_EQ(function2->GetArguments().size(), 3);


}

TEST_F(GlslStaticAnalyzerTest, TestImmediateTypeDependency){
    SourceFile src;

    src.SetContentMemory(R"(
        
        #version 430

        layout(local_size_x = 64) in;

        uniform uint numElements;

        layout(std430, binding = 0) buffer VecIn
        {
            dvec3 din[];
        };

        void main()
        {
            uint idx = gl_GlobalInvocationID.x;

            if(idx >= numElements)
            {
                return;
            }

            dmat3 hessian = ground_field_hessian(dvec3(0), 0, 0);

            idmat3 independentType;
        }

    )");

    CodeDependency deps = analyzer->Analyze(src, GetCppDependencies());


    ASSERT_EQ(deps.functionDependencies.size(), 1);

    const FunctionDependency* function1 = &deps.functionDependencies[0];

    ASSERT_EQ(function1->GetFunctionName(), "ground_field_hessian");

    ASSERT_EQ(function1->GetArguments().size(), 3);

    ASSERT_EQ(deps.structDependencies.size(), 1);

    const StructDependency* struct1 = &deps.structDependencies[0];

    ASSERT_EQ(struct1->GetTypeName(), "idmat3");



}
