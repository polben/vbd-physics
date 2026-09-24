#include "compute_linker.h"
#include "function_tokenizer.h"
#include "shared_function.h"
#include <iostream>
#include <memory>
#include <ostream>
#include <string>
#include <vector>


ComputeLinker::ComputeLinker(){
    this->tokenizer = std::make_unique<FunctionTokenizer>();
}


bool ComputeLinker::RefLink(std::string& shaderCode){

    const std::vector<SharedFunction> referencedFunctions = tokenizer->SearchDependencies(shaderCode);

    size_t mainPos = shaderCode.find(VOID_MAIN);

    if (mainPos == std::string::npos){
        return false;
    }

    size_t insertFrom = mainPos - 1;

    std::string functionBlock;
    for(const SharedFunction& sFun : referencedFunctions){
        functionBlock += sFun.GetFunction();
    }

    if(referencedFunctions.size() > 0){
        shaderCode.insert(insertFrom, functionBlock);
        //std::cout << shaderCode << std::endl;
    }

    return true;
}




