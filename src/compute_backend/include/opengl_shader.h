#pragma once

#include <glad/gl.h>

#include <fstream>
#include <sstream>
#include <iostream>
#include <string>

#include "scalars_math.h"

class OpenGLComputeShader
{
public:
    OpenGLComputeShader() = default;

    explicit OpenGLComputeShader(const std::string& path)
    {
        loadFromFile(path);
    }

    ~OpenGLComputeShader()
    {
        release();
    }

    OpenGLComputeShader(const OpenGLComputeShader&) = delete;
    OpenGLComputeShader& operator=(const OpenGLComputeShader&) = delete;

    bool loadFromFile(const std::string& path)
    {
        release();

        const std::string source = readTextFile(path);
        if (source.empty())
        {
            std::cerr << "Compute shader file is empty or missing: " << path << std::endl;
            return false;
        }

        const char* sourcePtr = source.c_str();

        GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
        glShaderSource(shader, 1, &sourcePtr, nullptr);
        glCompileShader(shader);

        if (!checkShader(shader, path))
        {
            glDeleteShader(shader);
            return false;
        }

        m_program = glCreateProgram();
        glAttachShader(m_program, shader);
        glLinkProgram(m_program);

        glDeleteShader(shader);

        if (!checkProgram(m_program, path))
        {
            release();
            return false;
        }

        return true;
    }

    void use() const
    {
        glUseProgram(m_program);
    }

    void dispatch(unsigned int xGroups, unsigned int yGroups = 1, unsigned int zGroups = 1) const
    {
        glDispatchCompute(xGroups, yGroups, zGroups);
    }

    GLuint id() const
    {
        return m_program;
    }

    void setFloat(const char* name, float value) const
    {
        glUniform1f(glGetUniformLocation(m_program, name), value);
    }

    void setUInt(const char* name, unsigned int value) const
    {
        glUniform1ui(glGetUniformLocation(m_program, name), value);
    }

    void setVec3(const char* name, const float3& value) const
    {
        glUniform3f(
            glGetUniformLocation(m_program, name),
            value.x,
            value.y,
            value.z
        );
    }

private:
    GLuint m_program = 0;

    void release()
    {
        if (m_program != 0)
        {
            glDeleteProgram(m_program);
            m_program = 0;
        }
    }

    static std::string readTextFile(const std::string& path)
    {
        std::ifstream file(path);

        if (!file.is_open())
        {
            return "";
        }

        std::stringstream buffer;
        buffer << file.rdbuf();

        return buffer.str();
    }

    static bool checkShader(GLuint shader, const std::string& path)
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

        std::cerr << "Compute shader compile failed: " << path << std::endl;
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

        std::cerr << "Compute shader link failed: " << path << std::endl;
        std::cerr << log << std::endl;

        return false;
    }
};