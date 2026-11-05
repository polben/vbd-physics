#pragma once


#include "compute_buffer_manager.h"
#include "compute_linker.h"
#include "dispatch_config.h"
#include "opengl_context.h"
#include "shader_parser.h"
#include <map>
#include <memory>
#include <string>

class DispatchInfo{
    
public:
    int numInvocations = 0;
    double avgExecutionTimeMs = 0;
    double totalExecutionTimeMs = 0;



};

class ComputeDispatcher{

public:
    ComputeDispatcher(OpenglContext* context, ComputeBufferManager* bufferManager);

    ~ComputeDispatcher(){
    }

    bool Dispatch(const std::string& shaderFileName, const DispatchConfig& dispatchConfig, double* outElapsed = nullptr, int* outDispatchedGroupCount = nullptr);
    ComputeBufferManager* GetBufferManager (){
        return bufferManager;
    }

    const std::map<std::string, DispatchInfo>& GetDispatchInfoMap() const {
        return dispatchInfoMap;
    }
    
private:

    bool loadShaderByName(const std::string& shaderFileName, GLuint& outProgramId, std::string* generatedCode);
    bool checkShader(GLuint shader, const std::string& path);
    bool checkProgram(GLuint program, const std::string& path);
    void printLineNumberedShader(const std::string& shaderCode);


    ComputeShaderParser shaderParser;
    std::unique_ptr<ComputeLinker> computeLinker;

private:
    OpenglContext* openglContext;
    ComputeBufferManager* bufferManager;
    std::map<std::string, GLuint> loadedShaders;
    std::map<std::string, DispatchInfo> dispatchInfoMap;
};