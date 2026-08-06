#pragma once

#include "text_reader.h"

#include <string>
#include <vector>
#include <regex>
#include <iostream>

struct ShaderBufferInfo
{
    int binding = -1;

    // Example: PositionBuffer
    std::string blockName;

    // Example: positions
    std::string variableName;
};

struct ShaderUniformInfo
{
    // Example: float, uint, vec3, mat4
    std::string type;

    // Example: u_deltaTime
    std::string name;
};

class ComputeShaderParser
{
public:
    bool parseFile(const std::string& shaderName);

    bool parseSource(const std::string& shaderCode);

    int getLocalSizeX() const;

    const std::vector<ShaderBufferInfo>& getBuffers() const;

    const std::vector<ShaderUniformInfo>& getUniforms() const;

    void printDebug() const;

    static std::string removeComments(const std::string& source);

    void parseLocalSizeX(const std::string& source);

    void parseBuffers(const std::string& source);

    static std::string parseBufferVariableName(const std::string& body);

    void parseUniforms(const std::string& source);

private:
    int localSizeX = 1;

    std::vector<ShaderBufferInfo> buffers;
    std::vector<ShaderUniformInfo> uniforms;
};