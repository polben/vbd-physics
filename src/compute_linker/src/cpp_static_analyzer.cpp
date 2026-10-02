#include "cpp_static_analyzer.h"
#include "code_dependency.h"
#include "file_reader.h"
#include "source_file.h"

#include "clang/AST/Decl.h"
#include "clang/ASTMatchers/ASTMatchFinder.h"
#include "clang/ASTMatchers/ASTMatchers.h"
#include "clang/Tooling/Tooling.h"
#include <stdexcept>
#include <vector>

using namespace clang;
using namespace clang::ast_matchers;
using namespace clang::tooling;

namespace
{

class StructMatcher : public MatchFinder::MatchCallback
{
public:
    std::vector<StructDependency> foundStructDependencies;

    void run(const MatchFinder::MatchResult& result) override
    {
        const auto* decl =
            result.Nodes.getNodeAs<RecordDecl>("struct");

        if (!decl)
            return;

        StructDependency dependency(decl->getNameAsString());

        for (const FieldDecl* field : decl->fields())
        {
            dependency.AddField(
                field->getType().getAsString(),
                field->getNameAsString()
            );
        }

        foundStructDependencies.push_back(std::move(dependency));

    }
};

class FunctionMatcher : public MatchFinder::MatchCallback
{
public:
    std::vector<FunctionDependency> matchedFunctions;

    void run(const MatchFinder::MatchResult& result) override
    {
        const auto* function = result.Nodes.getNodeAs<FunctionDecl>("function");

        if(!function){
            return;
        }

        FunctionDependency funcDep;

        // name and qualified name with ::
        funcDep.SetName(function->getNameAsString());
        funcDep.SetQualifiedName(function->getQualifiedNameAsString());

        // Return type
        funcDep.SetReturnType(
            function->getReturnType().getAsString()
        );

        // Arguments
        for (const ParmVarDecl* param : function->parameters())
        {
            funcDep.AddArgument(
                param->getType().getAsString(),
                param->getNameAsString()
            );
        }

        // Function body
        if (const Stmt* body = function->getBody())
        {
            SourceManager& sourceManager = *result.SourceManager;

            CharSourceRange range =
                CharSourceRange::getTokenRange(body->getSourceRange());

            std::string bodyText =
                Lexer::getSourceText(
                    range,
                    sourceManager,
                    result.Context->getLangOpts()
                ).str();

            funcDep.SetBody(bodyText);
        }

        matchedFunctions.push_back(std::move(funcDep));

    }
};



}


CppStaticAnalyzer::CppStaticAnalyzer(){
}

std::vector<std::string> CppStaticAnalyzer::getClangArgs()
{
    std::vector<std::string> args;

    const auto root =
        FileReader::ProjectRootDirectory() / "src";

    for (const auto& entry :
         std::filesystem::recursive_directory_iterator(root))
    {
        if (!entry.is_directory())
            continue;

        args.push_back("-I" + entry.path().string());
    }

    args.push_back("-x");
    args.push_back("c++");
    args.push_back("-std=c++20");

    return args;
}



CodeDependency CppStaticAnalyzer::ParseDependencies(const std::vector<SourceFile>& sources)
{
    

    MatchFinder finder;
    StructMatcher structMatcher;
    FunctionMatcher functionMatcher;

    finder.addMatcher(
        recordDecl(
            isStruct(),
            isDefinition()
        ).bind("struct"),
        &structMatcher
    );

    finder.addMatcher(
        functionDecl(
            isDefinition()
        ).bind("function"),
        &functionMatcher
    );

    const auto args = getClangArgs();

    for (const auto& source : sources)
    {
        // skip shader files here
        if(source.GetFilename().find(".comp") != std::string::npos){
            continue;
        }

        std::string code;

        if (source.GetFilePath().extension() == ".h") // create a synthetic .cpp file
        {
            code =
                "#include \"" +
                std::filesystem::absolute(
                    source.GetFilePath()
                ).string() +
                "\"\n";
        }
        else
        {
            code = source.GetFileContent();
        }

        const std::string filename =
            source.GetFilePath().extension() == ".h"
                ? "synthetic.cpp"
                : source.GetFilePath().string();

        const bool success =
            runToolOnCodeWithArgs(
                newFrontendActionFactory(&finder)->create(),
                code,
                args,
                filename
            );

        if (!success)
        {
            throw std::runtime_error(
                "Failed to parse: " +
                source.GetFilePath().string()
            );
        }
    }

    CodeDependency resultDependencies;
    resultDependencies.structDependencies = std::move(structMatcher.foundStructDependencies);
    resultDependencies.functionDependencies = std::move(functionMatcher.matchedFunctions);
    
    return resultDependencies;
}
