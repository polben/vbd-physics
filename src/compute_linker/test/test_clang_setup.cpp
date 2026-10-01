#include <gtest/gtest.h>

#include <string>

#include "clang/AST/ASTContext.h"
#include "clang/AST/Decl.h"
#include "clang/ASTMatchers/ASTMatchFinder.h"
#include "clang/Tooling/Tooling.h"

using namespace clang;
using namespace clang::ast_matchers;
using namespace clang::tooling;


namespace
{

class FunctionMatcher : public MatchFinder::MatchCallback
{
public:

    const FunctionDecl* function = nullptr;

    void run(const MatchFinder::MatchResult& result) override
    {
        function = result.Nodes.getNodeAs<FunctionDecl>("function");
    }
};

}


TEST(Clang, FindsFunction)
{
    const std::string source = R"(
        float add(float a, float b)
        {
            return a + b;
        }
    )";

    FunctionMatcher callback;

    MatchFinder finder;

    finder.addMatcher(
        functionDecl(
            isDefinition()
        ).bind("function"),
        &callback
    );

    const bool parsed = runToolOnCode(
        newFrontendActionFactory(&finder)->create(),
        source
    );

    ASSERT_TRUE(parsed);
    ASSERT_NE(callback.function, nullptr);

    EXPECT_EQ(
        callback.function->getNameAsString(),
        "add"
    );


    EXPECT_EQ(
        callback.function->getReturnType().getAsString(),
        "float"
    );

    ASSERT_EQ(
        callback.function->getNumParams(),
        2
    );

    EXPECT_EQ(
        callback.function->getParamDecl(0)->getNameAsString(),
        "a"
    );

    EXPECT_EQ(
        callback.function->getParamDecl(0)->getType().getAsString(),
        "float"
    );

    EXPECT_EQ(
        callback.function->getParamDecl(1)->getNameAsString(),
        "b"
    );

    EXPECT_EQ(
        callback.function->getParamDecl(1)->getType().getAsString(),
        "float"
    );
}