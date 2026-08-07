#pragma once

#include "opengl_context.h"
#include "activate_context.h"
#include "scalars_math.h"
#include "shader_parser.h"
#include "compute_buffer_manager.h"

#include <string>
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
    ~ComputeShader();

    ComputeShader(
        std::string shaderName,
        OpenglContext* owningContext,
        ComputeBufferManager* bufferManager,
        std::vector<std::string> bufferNames,
        std::vector<std::string> uniformNames
    );

    ComputeShader(        
        OpenglContext* owningContext,
        ComputeBufferManager* bufferManager
    );

    bool dispatch(int numThreads, std::vector<ShaderUniform> uniforms);

private:
    void cacheUniformInfo();

    void cacheUniformLocations();

    bool uniformMatchesShaderType(
        const ShaderUniform& uniform,
        const std::string& shaderType);

    bool checkShader(GLuint shader, const std::string& path);

    static bool checkProgram(GLuint program, const std::string& path);

    bool checkBufferNames();

    bool checkUniformNames();

private:
    GLuint m_program = 0;
    ComputeBufferManager* bufferManager;

    std::vector<std::string> bufferNames;
    std::vector<std::string> uniformNames;

    std::unordered_map<std::string, ShaderUniformInfo> uniformInfoByName;
    std::unordered_map<std::string, GLint> uniformLocationByName;

    OpenglContext* ownerContext = nullptr;
    ComputeShaderParser shaderParser;
};