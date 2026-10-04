#include "glsl_lexer.h"

#include <gtest/gtest.h>
#include <filesystem>
#include <vector>

#include "source_file.h"
#include "file_reader.h"

class TestGlslLexer : public ::testing::Test{
public:
    std::unique_ptr<GlslLexer> glslLexer;

    const std::vector<SourceFile>& GetShaderSources() { return testShaders; }
    
protected:
    void SetUp() override{
        glslLexer = std::make_unique<GlslLexer>();

        std::filesystem::path testDir = FileReader::ProjectRootDirectory() / "src" / "compute_linker" / "test" / "test_source_files";
        std::filesystem::path testShaderDir = testDir / "shaders";

        testShaders = FileReader::GetSourceFiles(testShaderDir, SourceReadMode::ALL);
    }   

    void TearDown() override{
        

    }

private:
    std::vector<SourceFile> testShaders;

};


TEST_F(TestGlslLexer, LexSimpleCompute){
    const SourceFile* simpleCompSrc = nullptr;
    for(const auto& src : GetShaderSources()){
        if(src.GetFilename() == "simple.comp"){
            simpleCompSrc = &src;
            break;
        }
    }

    ASSERT_NE(simpleCompSrc, nullptr) << "Could not find simple.comp";

    std::vector<Token> tokens = glslLexer->Analyze(*simpleCompSrc);
    
    ASSERT_FALSE(tokens.empty());

    // #version 430
    EXPECT_EQ(tokens[0].GetValue(), "#");
    EXPECT_EQ(tokens[1].GetValue(), "version");
    EXPECT_EQ(tokens[2].GetValue(), "430");

}

TEST_F(TestGlslLexer, LexFunctionCall){
    SourceFile src;

    src.SetContentMemory(
R"(
dvec3 a = InertaGradient(input1, input2);
)"  );

    
    std::vector<Token> tokens = glslLexer->Analyze(src);
    
    ASSERT_EQ(tokens[3].GetValue(), "InertaGradient");
    ASSERT_EQ(tokens[3].GetType(), TokenType::WORD);

}

TEST_F(TestGlslLexer, VoidIsKeytype){
    SourceFile src;

    src.SetContentMemory(
R"(void)"  );

    
    std::vector<Token> tokens = glslLexer->Analyze(src);
    
    ASSERT_EQ(tokens[0].GetValue(), "void");
    ASSERT_EQ(tokens[0].GetType(), TokenType::KEYTYPE);

}

TEST_F(TestGlslLexer, MainIsKeyword){
    SourceFile src;

    src.SetContentMemory(
R"(main)"  );

    
    std::vector<Token> tokens = glslLexer->Analyze(src);
    
    ASSERT_EQ(tokens[0].GetValue(), "main");
    ASSERT_EQ(tokens[0].GetType(), TokenType::KEYWORD);

}