#include "compute_buffer_manager.h"
#include <string>
#include <unordered_map>
#include "opengl_context.h"
#include "activate_context.h"

#include <GLFW/glfw3.h>



ComputeBufferManager::ComputeBufferManager(OpenglContext* ownerContext){
    this->ownerContext = ownerContext;
}

ComputeBufferManager::~ComputeBufferManager() {
    ActivateContext active(ownerContext);

    std::cout << "releasing compute buffers: " << bufferMap.size() << std::endl;

    for (auto& [bufferName, buffer] : bufferMap) {
        if (buffer != 0) {
            glDeleteBuffers(1, &buffer);
        }
    }

    bufferMap.clear();
}

void ComputeBufferManager::addBuffer(std::string bufferName){
    ActivateContext active(ownerContext);


    if(bufferMap.find(bufferName) == bufferMap.end()){
        GLuint buffer;
        glGenBuffers(1, &buffer);
        bufferMap.emplace(bufferName, buffer);
        bufferSizes.emplace(bufferName, 0);

    }else{
        std::cerr << "Buffer already added to buffer manager" << std::endl;
    }

}

bool ComputeBufferManager::hasBuffer(const std::string& bufferName) {
    return bufferMap.find(bufferName) != bufferMap.end();
}



bool ComputeBufferManager::getBufferId(std::string bufferName, GLuint& idOut){
    if(!hasBuffer(bufferName)){
        return false;
    }
    idOut = bufferMap[bufferName];

    return true;
}

int ComputeBufferManager::NumElements(const std::string& bufferName){
    if(!hasBuffer(bufferName)){
        std::cout << "No size for unknown buffer name: " << bufferName << std::endl;
        return -1;
    }


    return bufferSizes[bufferName];
}
