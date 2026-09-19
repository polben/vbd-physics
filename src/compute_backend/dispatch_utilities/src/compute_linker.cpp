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

    size_t pos = shaderCode.find(OPENGL_VERSION);

    if (pos == std::string::npos){
        return false;
    }

    size_t insertFrom = pos + OPENGL_VERSION.size();
    while(shaderCode[insertFrom] != '\n'){
        insertFrom++;
    }
    insertFrom++;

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




