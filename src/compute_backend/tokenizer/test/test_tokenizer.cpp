#include "function_tokenizer.h"
#include "gtest/gtest.h"
#include <gtest/gtest.h>
#include <memory>



class TokenizerTest : public ::testing::Test{
public:
    std::unique_ptr<FunctionTokenizer> tokenizer;

protected:
    void SetUp() override{
        tokenizer = std::make_unique<FunctionTokenizer>();
    }   

    void TearDown() override{
        

    }

};

TEST_F(TokenizerTest, TestFilesFound)
{
    ASSERT_TRUE(tokenizer->Init());
}
