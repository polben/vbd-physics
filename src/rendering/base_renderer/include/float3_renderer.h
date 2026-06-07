#pragma once

#include <glad/gl.h>

#include <vector>

#include "scalars_math.h"
#include "camera.h"

struct PositionAttributeBuffer
{
    GLuint vao = 0;
    std::vector<GLuint> vbos;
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
    bool createFloat3AttributeBuffer(
        const std::vector<int>& shaderAttributeLocations
    );

    bool uploadFloat3Data(
        int vboIndex,
        const float3* data,
        int count
    );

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
    bool isValidVboIndex(
        const PositionAttributeBuffer& buffer,
        int vboIndex
    ) const;

    bool isValidBuffer() const;
    bool isValidShaderProgram() const;

    bool compileShader(GLuint shader, const char* source);
    void deleteBuffer();


private:
    PositionAttributeBuffer buffer;
    GLuint shaderProgram = 0;
    bool initialized;

};