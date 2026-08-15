#pragma once


#include "compute_buffer_manager.h"
#include "dispatch_config.h"
#include "opengl_context.h"
#include "shader_parser.h"
#include <map>
#include <string>

class ComputeDispatcher{

public:
    ComputeDispatcher(OpenglContext* context, ComputeBufferManager* bufferManager);

    ~ComputeDispatcher(){
    }

    bool Dispatch(const std::string& shaderFileName, const DispatchConfig& dispatchConfig, double* outElapsed = nullptr);
    ComputeBufferManager* GetBufferManager (){
        return bufferManager;
    }

private:

    bool loadShaderByName(const std::string& shaderFileName, GLuint& outProgramId);
    bool checkShader(GLuint shader, const std::string& path);
    bool checkProgram(GLuint program, const std::string& path);

    ComputeShaderParser shaderParser;

private:
    OpenglContext* openglContext;
    ComputeBufferManager* bufferManager;
    std::map<std::string, GLuint> loadedShaders;
};