#pragma once

#include <string>
#include <unordered_map>
#include "opengl_context.h"
#include "activate_context.h"

#include <GLFW/glfw3.h>
#include <vector>



class ComputeBufferManager{

public:
    ComputeBufferManager(OpenglContext* ownerContext){
        this->ownerContext = ownerContext;
    }

    ~ComputeBufferManager() {
        ActivateContext active(ownerContext);

        std::cout << "releasing compute buffers: " << bufferMap.size() << std::endl;

        for (auto& [bufferName, buffer] : bufferMap) {
            if (buffer != 0) {
                glDeleteBuffers(1, &buffer);
            }
        }

        bufferMap.clear();
    }

    void addBuffer(std::string bufferName){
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

    bool hasBuffer(const std::string& bufferName) const {
        return bufferMap.find(bufferName) != bufferMap.end();
    }

    template<typename T>
    void setData(const std::string& bufferName, const std::vector<T>& data)
    {
        if (!hasBuffer(bufferName))
        {
            std::cout << "SET data failed, no such buffer" << std::endl;
            return;
        }

        ActivateContext active(ownerContext);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, bufferMap.at(bufferName));

        glBufferData(
            GL_SHADER_STORAGE_BUFFER,
            static_cast<GLsizeiptr>(data.size() * sizeof(T)),
            data.empty() ? nullptr : data.data(),
            GL_DYNAMIC_COPY
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        bufferSizes[bufferName] = static_cast<int>(data.size());
    }

    template<typename T>
    void getData(const std::string& bufferName, std::vector<T>& outData)
    {
        if (!hasBuffer(bufferName))
        {
            std::cout << "GET data failed, no such buffer" << std::endl;
            return;
        }

        ActivateContext active(ownerContext);

        const int count = bufferSizes[bufferName];

        outData.resize(count);

        if (count == 0)
        {
            return;
        }

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, bufferMap.at(bufferName));

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            static_cast<GLsizeiptr>(count * sizeof(T)),
            outData.data()
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    }

    bool getBufferId(std::string bufferName, GLuint& idOut){
        if(!hasBuffer(bufferName)){
            return false;
        }
        idOut = bufferMap[bufferName];

        return true;
    }

private:
    OpenglContext* ownerContext;
    std::unordered_map<std::string, GLuint> bufferMap;
    std::unordered_map<std::string, int> bufferSizes;
};