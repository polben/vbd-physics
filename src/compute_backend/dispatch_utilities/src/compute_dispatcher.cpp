#include "compute_dispatcher.h"
#include "compute_linker.h"
#include "dispatch_config.h"
#include "logging.h"
#include "opengl_context.h"
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>


ComputeDispatcher::ComputeDispatcher(OpenglContext* context, ComputeBufferManager* bufferManager)
{   
    this->openglContext = context;
    this->bufferManager = bufferManager;

    this->computeLinker = std::make_unique<ComputeLinker>();
}


bool ComputeDispatcher::Dispatch(const std::string& shaderFileName, const DispatchConfig& dispatchConfig, double* outElapsed, int* outDispatchedGroupCount)
{
    ActivateContext active(openglContext);


    GLuint shaderProgram;

    auto it = loadedShaders.find(shaderFileName);

    std::string generatedCode;
    if(it == loadedShaders.end()){
        if(!loadShaderByName(shaderFileName, shaderProgram, &generatedCode)){
            std::cerr << "could not load shader file: " << shaderFileName << std::endl;
            throw std::runtime_error("shader does not exist");
            return false;
        }

        loadedShaders.emplace(shaderFileName, shaderProgram);

    }else{
        shaderProgram = it->second;
    }


    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);


    for (std::size_t i = 0; i < dispatchConfig.bufferNames.size(); i++)
    {
        const std::string& bindingBufferName = dispatchConfig.bufferNames[i];

        GLuint bindingBufferId = 0;

        if (!bufferManager->getBufferId(bindingBufferName, bindingBufferId))
        {
            std::cerr << bindingBufferName
                        << " does not exist." << std::endl;
            printLineNumberedShader(generatedCode);

            throw std::runtime_error("binding buffer does not exist");
            return false;
        }

        glBindBufferBase(
            GL_SHADER_STORAGE_BUFFER,
            static_cast<GLuint>(i),
            bindingBufferId
        );
    }

    glUseProgram(shaderProgram);


    for (const ComputeUniform& uniform : dispatchConfig.uniforms)
    {
        GLuint location = glGetUniformLocation(
            shaderProgram,
            uniform.name.c_str()
        );

        if(location == -1){
            std::cerr << "uniform: " << uniform.name << " was not found in shader code: " << shaderFileName << std::endl;
            printLineNumberedShader(generatedCode);
            glUseProgram(0);
            throw std::runtime_error("uniform does not exist");
            return false;
        }

        switch (uniform.GetType())
        {
            case UniformType::INT:
                glUniform1i(location, uniform.intValue);
                break;

            case UniformType::UINT:
                glUniform1ui(location, uniform.uIntValue);
                break;

            case UniformType::FLOAT:
                glUniform1f(location, uniform.floatValue);
                break;

            case UniformType::DOUBLE:
                glUniform1d(location, uniform.doubleValue);
                break;

            case UniformType::FLOAT3:
                glUniform3f(
                    location,
                    uniform.float3Value.x,
                    uniform.float3Value.y,
                    uniform.float3Value.z
                );
                break;

            case UniformType::DOUBLE3:
                glUniform3d(
                    location,
                    uniform.double3Value.x,
                    uniform.double3Value.y,
                    uniform.double3Value.z
                );
                break;

            case UniformType::DVEC3:
                glUniform3d(
                    location,
                    uniform.dvec3Value.x,
                    uniform.dvec3Value.y,
                    uniform.dvec3Value.z
                );
                break;

            default:
                std::cerr << "Unkown uniform type" << std::endl;
                printLineNumberedShader(generatedCode);
                glUseProgram(0);
                return false;
        }
    }

    GLint workGroupSize[3];

    glGetProgramiv(
        shaderProgram,
        GL_COMPUTE_WORK_GROUP_SIZE,
        workGroupSize
    );


    const unsigned int groupCount =
            (dispatchConfig.numThreads + workGroupSize[0] - 1) / workGroupSize[0];
            
    auto start = std::chrono::high_resolution_clock::now();

    glDispatchCompute(groupCount, 1, 1);


    glMemoryBarrier(
        GL_SHADER_STORAGE_BARRIER_BIT |
        GL_BUFFER_UPDATE_BARRIER_BIT
    );

    glFinish();

    glUseProgram(0);

    auto end = std::chrono::high_resolution_clock::now();
    const auto duration =
            std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    if(outElapsed){
        *outElapsed = duration.count();
    }

    if(outDispatchedGroupCount){
        *outDispatchedGroupCount = groupCount;
    }

    DispatchInfo& dispatchInfo = dispatchInfoMap[shaderFileName];

    dispatchInfo.numInvocations++;
    dispatchInfo.totalExecutionTimeMs += duration.count();

    dispatchInfo.avgExecutionTimeMs =
        dispatchInfo.totalExecutionTimeMs /
    static_cast<double>(dispatchInfo.numInvocations);
    
    return true;

}


bool ComputeDispatcher::loadShaderByName(const std::string& shaderFileName, GLuint& outProgramId, std::string* generatedCode){
    std::string operatorShaderName = shaderFileName;

    std::string shaderCode;

    if (!FileReader::readTextFile(operatorShaderName, shaderCode))
    {
        return false;
    }

    if (shaderCode.empty())
    {
        std::cerr << "Compute shader file is empty or missing: "
                    << operatorShaderName << std::endl;
        return false;
    }

    const auto& deps = computeLinker->SearchDependencies(shaderCode);
    if(!computeLinker->LinkShader(&shaderCode, &deps)){
        std::cout << "Failed to link: " << shaderFileName << std::endl;
        std::cout << "shader code" << std::endl;
        printLineNumberedShader(shaderCode);
        return false;
    }

    const char* sourcePtr = shaderCode.c_str();

    GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
    glShaderSource(shader, 1, &sourcePtr, nullptr);
    glCompileShader(shader);

    if (!checkShader(shader, operatorShaderName))
    {
        glDeleteShader(shader);
        std::cerr << "Compile failed" << std::endl;
        printLineNumberedShader(shaderCode);
        return false;
    }

    GLuint program = glCreateProgram();
    glAttachShader(program, shader);
    glLinkProgram(program);

    glDeleteShader(shader);

    if (!checkProgram(program, operatorShaderName))
    {
        std::cerr << "Internal link failed" << std::endl;
        printLineNumberedShader(shaderCode);
        if (program != 0)
        {
            glDeleteProgram(program);
            program = 0;
        }
        return false;
    }

    outProgramId = program;
    if(generatedCode != nullptr){
        *generatedCode = shaderCode;
    }
    return true;
}

bool ComputeDispatcher::checkShader(GLuint shader, const std::string& path)
{
    GLint success = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);

    if (success == GL_TRUE)
    {
        return true;
    }

    GLint logLength = 0;
    glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &logLength);

    std::string log(logLength, '\0');
    glGetShaderInfoLog(shader, logLength, nullptr, log.data());

    std::cerr << "Compute shader compile failed: "
                << path << std::endl;

    std::cerr << log << std::endl;

    return false;
}

bool ComputeDispatcher::checkProgram(GLuint program, const std::string& path)
{
    GLint success = 0;
    glGetProgramiv(program, GL_LINK_STATUS, &success);

    if (success == GL_TRUE)
    {
        return true;
    }

    GLint logLength = 0;
    glGetProgramiv(program, GL_INFO_LOG_LENGTH, &logLength);

    std::string log(logLength, '\0');
    glGetProgramInfoLog(program, logLength, nullptr, log.data());

    std::cerr << "Compute shader link failed: "
                << path << std::endl;

    std::cerr << log << std::endl;

    return false;
}

void ComputeDispatcher::printLineNumberedShader(const std::string& shaderCode)
{
    std::istringstream stream(shaderCode);
    std::string line;
    int lineNumber = 1;

    while (std::getline(stream, line))
    {
        std::cout
            << std::setw(4) << lineNumber
            << " | "
            << line
            << '\n';

        ++lineNumber;
    }
}
