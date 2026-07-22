#pragma once

#include "opengl_context.h"
#include "activate_context.h"
#include "scalars_math.h"
#include "shader_parser.h"
#include "text_reader.h"
#include "compute_buffer_manager.h"

#include <string>
#include <iostream>
#include <glad/gl.h>
#include <vector>
#include <unordered_map>

struct ShaderUniform
{
    enum class Type
    {
        Int,
        UInt,
        Float,
        Bool,
        Float3
    };

    std::string name;
    Type type;

    int intValue = 0;
    unsigned int uintValue = 0;
    float floatValue = 0.0f;
    bool boolValue = false;
    float3 float3Value;

    ShaderUniform(const std::string& name, int value)
        : name(name), type(Type::Int), intValue(value)
    {
    }

    ShaderUniform(const std::string& name, unsigned int value)
        : name(name), type(Type::UInt), uintValue(value)
    {
    }

    ShaderUniform(const std::string& name, float value)
        : name(name), type(Type::Float), floatValue(value)
    {
    }

    ShaderUniform(const std::string& name, bool value)
        : name(name), type(Type::Bool), boolValue(value)
    {
    }

    ShaderUniform(const std::string& name, float3 value)
        : name(name), type(Type::Float3), float3Value(value)
    {
    }
};

class ComputeShader
{
public:
    ~ComputeShader()
    {
        ActivateContext active(ownerContext);

        std::cout << "releasing compute shader" << std::endl;

        if (m_program != 0)
        {
            glDeleteProgram(m_program);
            m_program = 0;
        }
    }

    ComputeShader(
        std::string shaderName,
        OpenglContext* owningContext,
        ComputeBufferManager& bufferManager,
        std::vector<std::string> bufferNames,
        std::vector<std::string> uniformNames)
        :
        bufferManager(bufferManager),
        bufferNames(bufferNames),
        uniformNames(uniformNames),
        ownerContext(owningContext)
    {
        ActivateContext active(ownerContext);

        std::cout << "Bindings are not validated, everything can be binding 0" << std::endl;
        
        if (ownerContext == nullptr)
        {
            std::cerr << "ComputeShader received null OpenglContext." << std::endl;
            return;
        }

        if (!shaderParser.parseFile(shaderName))
        {
            std::cerr << "Failed to parse compute shader: "
                      << shaderName << std::endl;
            return;
        }

        if (!checkBufferNames())
        {
            std::cerr << "Compute shader buffer declaration mismatch: "
                      << shaderName << std::endl;
            return;
        }

        if (!checkUniformNames())
        {
            std::cerr << "Compute shader uniform declaration mismatch: "
                      << shaderName << std::endl;
            return;
        }


        std::string shaderCode;

        if (!TextReader::readTextFile(shaderName, shaderCode))
        {
            return;
        }

        if (shaderCode.empty())
        {
            std::cerr << "Compute shader file is empty or missing: "
                      << shaderName << std::endl;
            return;
        }

        const char* sourcePtr = shaderCode.c_str();

        GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
        glShaderSource(shader, 1, &sourcePtr, nullptr);
        glCompileShader(shader);

        if (!checkShader(shader, shaderName))
        {
            glDeleteShader(shader);
            return;
        }

        m_program = glCreateProgram();
        glAttachShader(m_program, shader);
        glLinkProgram(m_program);

        glDeleteShader(shader);

        if (!checkProgram(m_program, shaderName))
        {
            if (m_program != 0)
            {
                glDeleteProgram(m_program);
                m_program = 0;
            }
            return;
        }

        cacheUniformInfo();
        cacheUniformLocations();
    }

    bool dispatch(int numThreads, std::vector<ShaderUniform> uniforms)
    {
        ActivateContext active(ownerContext);
        

        int groupSize = shaderParser.getLocalSizeX();

        if (groupSize < 1)
        {
            std::cerr << "Invalid shader local_size_x." << std::endl;
            return false;
        }

        if (numThreads < 1)
        {
            std::cerr << "Dispatch at least 1 thread." << std::endl;
            return false;
        }

        if (uniforms.size() != uniformNames.size())
        {
            std::cerr << "Uniform count mismatch during dispatch." << std::endl;
            std::cerr << "Provided " << uniforms.size()
                      << ", expected " << uniformNames.size()
                      << "." << std::endl;
            return false;
        }

        const unsigned int particleCount =
            static_cast<unsigned int>(numThreads);

        const unsigned int groupCount =
            (particleCount + groupSize - 1) / groupSize;

        const std::vector<ShaderBufferInfo>& shaderBuffers =
            shaderParser.getBuffers();

        for (std::size_t i = 0; i < bufferNames.size(); i++)
        {
            const std::string& bindingBufferName = bufferNames[i];

            GLuint bindingBufferId = 0;

            if (!bufferManager.getBufferId(bindingBufferName, bindingBufferId))
            {
                std::cerr << bindingBufferName
                          << " does not exist." << std::endl;
                return false;
            }

            glBindBufferBase(
                GL_SHADER_STORAGE_BUFFER,
                static_cast<GLuint>(shaderBuffers[i].binding),
                bindingBufferId
            );
        }

        glUseProgram(m_program);

        for (std::size_t i = 0; i < uniforms.size(); i++)
        {
            const ShaderUniform& uniform = uniforms[i];

            if (uniform.name != uniformNames[i])
            {
                std::cerr << "Uniform order/name mismatch at index "
                          << i << "." << std::endl;

                std::cerr << "Provided: "
                          << uniform.name << std::endl;

                std::cerr << "Expected: "
                          << uniformNames[i] << std::endl;

                glUseProgram(0);
                return false;
            }

            auto infoIt = uniformInfoByName.find(uniform.name);

            if (infoIt == uniformInfoByName.end())
            {
                std::cerr << "Uniform not declared in shader: "
                          << uniform.name << std::endl;

                glUseProgram(0);
                return false;
            }

            const std::string& shaderType = infoIt->second.type;

            if (!uniformMatchesShaderType(uniform, shaderType))
            {
                std::cerr << "Uniform type mismatch for "
                          << uniform.name << "." << std::endl;

                std::cerr << "Shader expects: "
                          << shaderType << std::endl;

                glUseProgram(0);
                return false;
            }

            auto locationIt = uniformLocationByName.find(uniform.name);

            if (locationIt == uniformLocationByName.end())
            {
                std::cerr << "Uniform location not cached: "
                          << uniform.name << std::endl;

                glUseProgram(0);
                return false;
            }

            GLint location = locationIt->second;

            if (location == -1)
            {
                std::cerr << "Uniform has no active OpenGL location: "
                          << uniform.name << std::endl;

                glUseProgram(0);
                return false;
            }

            switch (uniform.type)
            {
                case ShaderUniform::Type::Int:
                    glUniform1i(location, uniform.intValue);
                    break;

                case ShaderUniform::Type::UInt:
                    glUniform1ui(location, uniform.uintValue);
                    break;

                case ShaderUniform::Type::Float:
                    glUniform1f(location, uniform.floatValue);
                    break;

                case ShaderUniform::Type::Bool:
                    glUniform1i(location, uniform.boolValue ? 1 : 0);
                    break;

                case ShaderUniform::Type::Float3:
                    glUniform3f(
                        location,
                        uniform.float3Value.x,
                        uniform.float3Value.y,
                        uniform.float3Value.z
                    );
                    break;
            }
        }


        glDispatchCompute(groupCount, 1, 1);

        

        glMemoryBarrier(
            GL_SHADER_STORAGE_BARRIER_BIT |
            GL_BUFFER_UPDATE_BARRIER_BIT
        );

        glUseProgram(0);

        return true;
    }

private:
    void cacheUniformInfo()
    {
        uniformInfoByName.clear();

        const std::vector<ShaderUniformInfo>& shaderUniforms =
            shaderParser.getUniforms();

        for (const ShaderUniformInfo& uniform : shaderUniforms)
        {
            uniformInfoByName.emplace(uniform.name, uniform);
        }
    }

    void cacheUniformLocations()
    {
        uniformLocationByName.clear();

        glUseProgram(m_program);

        for (const std::string& uniformName : uniformNames)
        {
            GLint location = glGetUniformLocation(
                m_program,
                uniformName.c_str()
            );

            if (location == -1)
            {
                std::cerr << "Warning: uniform has no active OpenGL location: "
                          << uniformName << std::endl;

                std::cerr << "This usually means the uniform was optimized out "
                          << "because it is not used in the shader." << std::endl;
            }

            uniformLocationByName.emplace(uniformName, location);
        }

        glUseProgram(0);
    }

    bool uniformMatchesShaderType(
        const ShaderUniform& uniform,
        const std::string& shaderType)
    {
        switch (uniform.type)
        {
            case ShaderUniform::Type::Int:
                return shaderType == "int";

            case ShaderUniform::Type::UInt:
                return shaderType == "uint";

            case ShaderUniform::Type::Float:
                return shaderType == "float";

            case ShaderUniform::Type::Bool:
                return shaderType == "bool";

            case ShaderUniform::Type::Float3:
                return shaderType == "vec3";
        }

        return false;
    }

    bool checkShader(GLuint shader, const std::string& path)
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

    static bool checkProgram(GLuint program, const std::string& path)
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

    bool checkBufferNames()
    {
        const std::vector<ShaderBufferInfo>& shaderBuffers =
            shaderParser.getBuffers();

        if (bufferNames.size() != shaderBuffers.size())
        {
            std::cerr << "Buffer count mismatch." << std::endl;

            std::cerr << "Constructor provided "
                      << bufferNames.size()
                      << " buffers, but shader declares "
                      << shaderBuffers.size()
                      << " buffers." << std::endl;

            return false;
        }

        for (std::size_t i = 0; i < bufferNames.size(); ++i)
        {
            const std::string& constructorBufferName = bufferNames[i];
            const ShaderBufferInfo& shaderBuffer = shaderBuffers[i];

            if (!bufferManager.hasBuffer(constructorBufferName))
            {
                std::cerr << "Buffer not found in ComputeBufferManager: "
                          << constructorBufferName << std::endl;
                return false;
            }

            if (constructorBufferName != shaderBuffer.variableName)
            {
                std::cerr << "Buffer mismatch at index "
                          << i << "." << std::endl;

                std::cerr << "Constructor provided: "
                          << constructorBufferName << std::endl;

                std::cerr << "Shader declares: "
                          << shaderBuffer.variableName << std::endl;

                std::cerr << "Shader block name: "
                          << shaderBuffer.blockName << std::endl;

                std::cerr << "Shader binding: "
                          << shaderBuffer.binding << std::endl;

                return false;
            }
        }

        return true;
    }

    bool checkUniformNames()
    {
        const std::vector<ShaderUniformInfo>& shaderUniforms =
            shaderParser.getUniforms();

        if (uniformNames.size() != shaderUniforms.size())
        {
            std::cerr << "Uniform count mismatch." << std::endl;

            std::cerr << "Constructor provided "
                      << uniformNames.size()
                      << " uniforms, but shader declares "
                      << shaderUniforms.size()
                      << " uniforms." << std::endl;

            return false;
        }

        for (std::size_t i = 0; i < uniformNames.size(); ++i)
        {
            const std::string& constructorUniformName = uniformNames[i];
            const ShaderUniformInfo& shaderUniform = shaderUniforms[i];

            if (constructorUniformName != shaderUniform.name)
            {
                std::cerr << "Uniform mismatch at index "
                          << i << "." << std::endl;

                std::cerr << "Constructor provided: "
                          << constructorUniformName << std::endl;

                std::cerr << "Shader declares: "
                          << shaderUniform.name << std::endl;

                std::cerr << "Shader uniform type: "
                          << shaderUniform.type << std::endl;

                return false;
            }
        }

        return true;
    }

private:
    GLuint m_program = 0;
    ComputeBufferManager& bufferManager;

    std::vector<std::string> bufferNames;
    std::vector<std::string> uniformNames;

    std::unordered_map<std::string, ShaderUniformInfo> uniformInfoByName;
    std::unordered_map<std::string, GLint> uniformLocationByName;

    OpenglContext* ownerContext = nullptr;
    ComputeShaderParser shaderParser;
};