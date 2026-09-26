#include "function_tokenizer.h"
#include "shared_function.h"
#include "text_reader.h"
#include <iostream>
#include <memory>
#include <ostream>
#include <string>
#include <vector>


FunctionTokenizer::FunctionTokenizer(){
    this->fileReader = std::make_unique<TextReader>();
    
    Init();

}

bool FunctionTokenizer::Init(){
    bool success = true;

    for(const std::string& fileName : linkableFiles){
        std::string rawFileCode;
        if(!fileReader->readTextFile(fileName, rawFileCode)){
            success = false;
            break;
        }
        StoreFileTokens(rawFileCode);
    }

    return success;
}

void FunctionTokenizer::StoreFileTokens(const std::string& fileContents){
    std::vector<std::string> rawFunctions;

    const std::string beginMarker = "//begin";
    const std::string endMarker   = "//end";

    size_t searchPos = 0;

    while (true)
    {
        size_t begin = fileContents.find(beginMarker, searchPos);

        if (begin == std::string::npos)
            break;

        // Start after the //begin marker
        size_t functionStart = begin + beginMarker.size();

        size_t end = fileContents.find(endMarker, functionStart);

        if (end == std::string::npos)
            break; // unmatched //begin

        // Extract everything between the markers
        std::string function =
            fileContents.substr(functionStart, end - functionStart);

        rawFunctions.push_back(function);

        searchPos = end + endMarker.size();
    }


    for(const std::string& funStr : rawFunctions){
        SharedFunction f = SharedFunction(funStr);
        functions.emplace(f.Name(), std::move(f));

    }


}

const SharedFunction& FunctionTokenizer::GetFunction(const std::string name){
    return functions.at(name);
}


std::vector<SharedFunction>
FunctionTokenizer::SearchDependencies(const std::string& code)
{
    std::vector<SharedFunction> foundFunctions;

    for (const auto& [name, fun] : StoredFunctions()) {
        size_t pos = code.find(name);

        //todo: important: this will fail on nested function like barrier(get_value(a, b), c)

        while (pos != std::string::npos) {
            // Find the opening parenthesis after the function name
            size_t open = code.find('(', pos + name.size());

            if (open == std::string::npos)
                break;

            // match exact name
            std::string_view functionName(code.data() + pos, open - pos);

            if (functionName != name) {
                pos = code.find(name, pos + 1);
                continue;
            }


            // Find the closing parenthesis
            size_t close = code.find(')', open + 1);

            if (close == std::string::npos)
                break;

            // Text between '(' and ')'
            std::string_view arguments(
                code.data() + open + 1,
                close - open - 1
            );

            // Count parameters
            size_t parameterCount = 0;

            if (!arguments.empty()) {
                parameterCount = 1;

                for (char c : arguments) {
                    if (c == ',')
                        ++parameterCount;
                }
            }

            if (parameterCount == fun.ParameterNames().size()) {
                foundFunctions.push_back(fun);
                break;
            }

            // Search for another occurrence of this function
            pos = code.find(name, close + 1);
        }
    }

    return foundFunctions;
}

