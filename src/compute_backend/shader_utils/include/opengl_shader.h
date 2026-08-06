#pragma once

#include <glad/gl.h>

#include <string>

#include "scalars_math.h"

class OpenGLComputeShader
{
public:
    OpenGLComputeShader() = default;

    explicit OpenGLComputeShader(const std::string& path);

    ~OpenGLComputeShader();

    OpenGLComputeShader(const OpenGLComputeShader&) = delete;
    OpenGLComputeShader& operator=(const OpenGLComputeShader&) = delete;

    bool loadFromFile(const std::string& path);

    void use() const;
    void dispatch(unsigned int xGroups, unsigned int yGroups = 1, unsigned int zGroups = 1) const;

    GLuint id() const;

    void setFloat(const char* name, float value) const;

    void setUInt(const char* name, unsigned int value) const;

    void setVec3(const char* name, const float3& value) const;

private:
    GLuint m_program = 0;

    void release();

    static std::string readTextFile(const std::string& path);

    static bool checkShader(GLuint shader, const std::string& path);

    static bool checkProgram(GLuint program, const std::string& path);
};