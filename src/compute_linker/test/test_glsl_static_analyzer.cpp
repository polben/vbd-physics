#include "code_dependency.h"
#include "glsl_static_analyzer.h"

#include <gtest/gtest.h>
#include <filesystem>

#include "source_file.h"
#include "file_reader.h"

class GlslStaticAnalyzerTest : public ::testing::Test{
public:
    std::unique_ptr<GlslStaticAnalyzer> analyzer;

    const std::vector<SourceFile>& GetShaderSources() { return testShaders; }
    
protected:
    void SetUp() override{
        analyzer = std::make_unique<GlslStaticAnalyzer>();

        std::filesystem::path testDir = FileReader::ProjectRootDirectory() / "src" / "compute_linker" / "test" / "test_source_files";
        std::filesystem::path testShaderDir = testDir / "shaders";

        testShaders = FileReader::GetSourceFiles(testShaderDir, SourceReadMode::ALL);
    }   

    void TearDown() override{
        

    }

private:
    std::vector<SourceFile> testShaders;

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

    CodeDependency deps = analyzer->Analyze(src);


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
