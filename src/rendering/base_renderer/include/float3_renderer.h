#pragma once

#include <glad/gl.h>

#include <cstddef>
#include <iostream>
#include <type_traits>
#include <vector>

#include "scalars_math.h"
#include "camera.h"

struct SSBO
{
    GLuint id = 0;
    GLuint binding = 0;

    std::size_t elementSize = 0;
    std::size_t elementCount = 0;
    GLsizeiptr byteSize = 0;
};

struct RendererBuffer
{
    /*
        Dummy VAO.

        Even when all data comes from SSBOs, OpenGL core profile draw calls
        generally still expect a VAO to be bound.
    */
    GLuint vao = 0;

    std::vector<SSBO> ssbos;
};

class Float3Renderer
{
public:
    Float3Renderer();
    virtual ~Float3Renderer();

    bool init();
    bool render(Camera& camera);
    void release();

protected:
    template <typename... T>
    bool createBuffer()
    {
        return createBufferFromElementSizes({ sizeof(T)... });
    }

    template <typename T>
    bool uploadBufferData(
        int ssboIndex,
        const T* data,
        int count
    )
    {
        static_assert(
            std::is_trivially_copyable<T>::value,
            "SSBO upload type must be trivially copyable"
        );

        if (!isValidBuffer())
        {
            std::cout << "SSBO buffer has not been created\n";
            return false;
        }

        if (data == nullptr)
        {
            std::cout << "Data cannot be nullptr\n";
            return false;
        }

        if (count <= 0)
        {
            std::cout << "Count must be greater than zero\n";
            return false;
        }

        if (!isValidSsboIndex(buffer, ssboIndex))
        {
            return false;
        }

        SSBO& ssbo =
            buffer.ssbos[static_cast<std::size_t>(ssboIndex)];

        if (ssbo.elementSize != sizeof(T))
        {
            std::cout << "SSBO element size mismatch at index "
                      << ssboIndex
                      << ". Created element size is "
                      << ssbo.elementSize
                      << ", uploaded element size is "
                      << sizeof(T)
                      << '\n';

            return false;
        }

        const GLsizeiptr byteSize =
            static_cast<GLsizeiptr>(sizeof(T) * count);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, ssbo.id);

        glBufferData(
            GL_SHADER_STORAGE_BUFFER,
            byteSize,
            data,
            GL_DYNAMIC_DRAW
        );

        /*
            Keep the buffer associated with its shader binding slot.
            Shader side should use:
            layout(std430, binding = N) buffer ...
        */
        glBindBufferBase(
            GL_SHADER_STORAGE_BUFFER,
            ssbo.binding,
            ssbo.id
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        ssbo.elementCount = static_cast<std::size_t>(count);
        ssbo.byteSize = byteSize;

        return true;
    }

    bool setShaderProgram(
        const char* vertexShaderText,
        const char* fragmentShaderText
    );

    bool beginRender();
    bool endRender();

    bool setMat4Uniform(
        const char* uniformName,
        const float* matrixData
    );

    virtual bool onRender(Camera& camera) = 0;
    virtual bool onInit() = 0;
    virtual void onRelease() = 0;

private:
    bool createBufferFromElementSizes(
        const std::vector<std::size_t>& elementSizes
    );

    bool isValidBuffer() const;
    bool isValidShaderProgram() const;

    bool isValidSsboIndex(
        const RendererBuffer& buffer,
        int ssboIndex
    ) const;

    bool compileShader(
        GLuint shader,
        const char* source
    );

    void deleteBuffer();
    void deleteShaderProgram();

private:
    RendererBuffer buffer;
    GLuint shaderProgram = 0;
    bool initialized = false;
};