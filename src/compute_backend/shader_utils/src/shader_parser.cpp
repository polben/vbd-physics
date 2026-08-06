#include "shader_parser.h"

#include "text_reader.h"

#include <string>
#include <vector>
#include <regex>
#include <iostream>

bool ComputeShaderParser::parseFile(const std::string& shaderName)
{
    std::string shaderCode;

    if (!TextReader::readTextFile(shaderName, shaderCode))
    {
        std::cerr << "Failed to read shader file: " << shaderName << std::endl;
        return false;
    }

    return parseSource(shaderCode);
}

bool ComputeShaderParser::parseSource(const std::string& shaderCode)
{
    buffers.clear();
    uniforms.clear();

    localSizeX = 1;

    std::string cleanCode = removeComments(shaderCode);

    parseLocalSizeX(cleanCode);
    parseBuffers(cleanCode);
    parseUniforms(cleanCode);

    return true;
}

int ComputeShaderParser::getLocalSizeX() const
{
    return localSizeX;
}

const std::vector<ShaderBufferInfo>& ComputeShaderParser::getBuffers() const
{
    return buffers;
}

const std::vector<ShaderUniformInfo>& ComputeShaderParser::getUniforms() const
{
    return uniforms;
}

void ComputeShaderParser::printDebug() const
{
    std::cout << "Local size X: " << localSizeX << std::endl;

    std::cout << "Buffers:" << std::endl;

    for (const ShaderBufferInfo& buffer : buffers)
    {
        std::cout << "  binding = " << buffer.binding
                    << ", blockName = " << buffer.blockName
                    << ", variableName = " << buffer.variableName
                    << std::endl;
    }

    std::cout << "Uniforms:" << std::endl;

    for (const ShaderUniformInfo& uniform : uniforms)
    {
        std::cout << "  type = " << uniform.type
                    << ", name = " << uniform.name
                    << std::endl;
    }
}


std::string ComputeShaderParser::removeComments(const std::string& source)
{
    std::string result = source;

    // Remove block comments: /* ... */
    result = std::regex_replace(
        result,
        std::regex(R"(/\*[\s\S]*?\*/)"),
        ""
    );

    // Remove line comments: // ...
    result = std::regex_replace(
        result,
        std::regex(R"(//[^\n\r]*)"),
        ""
    );

    return result;
}

void ComputeShaderParser::parseLocalSizeX(const std::string& source)
{
    /*
        Matches:

        layout(local_size_x = 256) in;

        Also works if there are other layout values:

        layout(local_size_x = 256, local_size_y = 1, local_size_z = 1) in;
    */

    std::regex localSizeRegex(
        R"(layout\s*\([^)]*local_size_x\s*=\s*(\d+)[^)]*\)\s*in\s*;)"
    );

    std::smatch match;

    if (std::regex_search(source, match, localSizeRegex))
    {
        localSizeX = std::stoi(match[1].str());
    }
    else
    {
        std::cerr << "Warning: local_size_x not found. Defaulting to 1." << std::endl;
        localSizeX = 1;
    }
}

void ComputeShaderParser::parseBuffers(const std::string& source)
{
    /*
        Matches this:

        layout(std430, binding = 0) buffer PositionBuffer
        {
            Float3 positions[];
        };

        Captures:
        1. binding index       -> 0
        2. block name          -> PositionBuffer
        3. block body          -> Float3 positions[];
    */

    std::regex bufferRegex(
        R"(layout\s*\([^)]*binding\s*=\s*(\d+)[^)]*\)\s*buffer\s+(\w+)\s*\{([\s\S]*?)\}\s*;)"
    );

    auto begin = std::sregex_iterator(source.begin(), source.end(), bufferRegex);
    auto end = std::sregex_iterator();

    for (auto it = begin; it != end; ++it)
    {
        const std::smatch& match = *it;

        ShaderBufferInfo info;
        info.binding = std::stoi(match[1].str());
        info.blockName = match[2].str();

        std::string body = match[3].str();

        info.variableName = parseBufferVariableName(body);

        buffers.push_back(info);
    }
}

std::string ComputeShaderParser::parseBufferVariableName(const std::string& body)
{
    /*
        Matches declarations inside buffer body, for example:

        Float3 positions[];
        vec4 data[];
        float values[];

        Captures:
        1. variable name
    */

    std::regex variableRegex(
        R"(\b\w+\s+(\w+)\s*(?:\[\s*\])?\s*;)"
    );

    std::smatch match;

    if (std::regex_search(body, match, variableRegex))
    {
        return match[1].str();
    }

    return "";
}

void ComputeShaderParser::parseUniforms(const std::string& source)
{
    /*
        Matches:

        uniform float u_deltaTime;
        uniform uint u_particleCount;
        uniform vec3 u_gravity;

        Captures:
        1. type
        2. name
    */

    std::regex uniformRegex(
        R"(\buniform\s+(\w+)\s+(\w+)\s*(?:\[[^\]]*\])?\s*;)"
    );

    auto begin = std::sregex_iterator(source.begin(), source.end(), uniformRegex);
    auto end = std::sregex_iterator();

    for (auto it = begin; it != end; ++it)
    {
        const std::smatch& match = *it;

        ShaderUniformInfo info;
        info.type = match[1].str();
        info.name = match[2].str();

        uniforms.push_back(info);
    }
}
