#pragma once


#include "shared_function.h"
#include "text_reader.h"
#include <map>
#include <memory>
#include <vector>


class FunctionTokenizer{
private:
    std::vector<std::string> linkableFiles = {
        "ipc_potentials.h",
        "ipc_derivatives.h",
        "ipc_second_derivatives.h",
    };

public:
    FunctionTokenizer();
    bool Init();

    const SharedFunction& GetFunction(const std::string name);
    std::map<std::string, SharedFunction>& StoredFunctions(){ return functions; }
    std::vector<SharedFunction> SearchDependencies(const std::string& code);

private:

    std::map<std::string, SharedFunction> functions;
    
    std::unique_ptr<TextReader> fileReader;

    void StoreFileTokens(const std::string& fileContents);

private:
    const std::string BEGIN = "//begin";
    const std::string END = "//end";
};