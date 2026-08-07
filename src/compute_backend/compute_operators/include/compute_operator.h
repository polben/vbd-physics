#pragma once


#include "compute_buffer_manager.h"
#include "compute_operand.h"
#include "opengl_context.h"
#include "shader_parser.h"
#include <memory>
#include <string>

class ComputeOperator{

public:

    static ComputeOperator* GetOperator(const std::string& shaderFileName, OpenglContext* openglContext){

        // crashes, when closing simulation context is destroyed, but compute operators still use that dangling pointer
        // for this, in a somewhat brainfunck way, contexts are reset
        static std::unordered_map<std::string, std::unique_ptr<ComputeOperator>> instances;
        
        for(auto& [name, op] : instances){
            op->Reset(openglContext);

        }

        auto& ptr = instances[shaderFileName];

        if (!ptr) {
            ptr = std::make_unique<ComputeOperator>(openglContext, shaderFileName);
        }

        return ptr.get();
    }

public:
    ComputeOperator(OpenglContext* context, const std::string& shaderFileName);

    ~ComputeOperator(){
        std::cout << "destorying compute operator" << std::endl;
    }

    void Reset(OpenglContext* context){
        this->openglContext = context;
        this->dispatchable = false;
        this->firstDispatch = true;
    }

    bool Dispatch(ComputeBufferManager* bufferManager, const ComputeOperand& operand);

    bool IsDispatchable(){
        return dispatchable;
    }

protected:

    ComputeShaderParser shaderParser;

    bool dispatchable = false;

private:
    bool firstDispatch = true;
    GLuint m_program = 0;

    bool loadShaderByName(std::string& shaderFileName);
    bool checkShader(GLuint shader, const std::string& path);
    bool checkProgram(GLuint program, const std::string& path);
  
    std::string shaderFileName;
    OpenglContext* openglContext;
};