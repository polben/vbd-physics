#include "float3_renderer.h"

#include <iostream>

Float3Renderer::Float3Renderer()
{
    initialized = false;
}

Float3Renderer::~Float3Renderer()
{
    if (shaderProgram != 0)
    {
        glDeleteProgram(shaderProgram);
        shaderProgram = 0;
    }

    deleteBuffer();
}

bool Float3Renderer::init()
{
    release();

    initialized = onInit();

    if (!initialized)
    {
        std::cout << "Failed to initialize renderer" << std::endl;
    }

    return initialized;
}

void Float3Renderer::release()
{
    if (!initialized)
    {
        return;
    }

    initialized = false;

    onRelease();

    if (shaderProgram != 0)
    {
        glDeleteProgram(shaderProgram);
        shaderProgram = 0;
    }

    deleteBuffer();
}

bool Float3Renderer::render(Camera& camera)
{
    if (!initialized)
    {
        std::cout << "Cannot render, renderer not initialized" << std::endl;
        return false;
    }

    if (!beginRender())
    {
        return false;
    }

    const bool renderResult = onRender(camera);

    const bool endResult = endRender();

    return renderResult && endResult;
}

bool Float3Renderer::setMat4Uniform(
    const char* uniformName,
    const float* matrixData
)
{
    // This works because beginRender() already calls glUseProgram (set shader)
    
    if (!isValidShaderProgram())
    {
        std::cout << "Shader program has not been created\n";
        return false;
    }

    if (uniformName == nullptr)
    {
        std::cout << "Uniform name cannot be nullptr\n";
        return false;
    }

    if (matrixData == nullptr)
    {
        std::cout << "Matrix data cannot be nullptr\n";
        return false;
    }

    const GLint uniformLocation =
        glGetUniformLocation(shaderProgram, uniformName);

    if (uniformLocation == -1)
    {
        std::cout << "Uniform not found: "
                  << uniformName
                  << '\n';

        return false;
    }

    glUniformMatrix4fv(
        uniformLocation,
        1,
        GL_FALSE,
        matrixData
    );

    return true;
}

void Float3Renderer::deleteBuffer()
{
    if (!buffer.vbos.empty())
    {
        glDeleteBuffers(
            static_cast<GLsizei>(buffer.vbos.size()),
            buffer.vbos.data()
        );

        buffer.vbos.clear();
    }

    if (buffer.vao != 0)
    {
        glDeleteVertexArrays(1, &buffer.vao);
        buffer.vao = 0;
    }
}

bool Float3Renderer::setShaderProgram(const char* vertexShaderText, const char* fragmentShaderText)
{
    GLuint vertexShader = glCreateShader(GL_VERTEX_SHADER);
    GLuint fragmentShader = glCreateShader(GL_FRAGMENT_SHADER);

    if (vertexShader == 0 || fragmentShader == 0)
    {
        std::cout << "Failed to create line shaders\n";

        if (vertexShader != 0)
        {
            glDeleteShader(vertexShader);
        }

        if (fragmentShader != 0)
        {
            glDeleteShader(fragmentShader);
        }

        return false;
    }

    if (!compileShader(vertexShader, vertexShaderText))
    {
        glDeleteShader(vertexShader);
        glDeleteShader(fragmentShader);
        return false;
    }

    if (!compileShader(fragmentShader, fragmentShaderText))
    {
        glDeleteShader(vertexShader);
        glDeleteShader(fragmentShader);
        return false;
    }

    shaderProgram = glCreateProgram();

    if (shaderProgram == 0)
    {
        std::cout << "Failed to create line shader program\n";

        glDeleteShader(vertexShader);
        glDeleteShader(fragmentShader);

        return false;
    }

    glAttachShader(shaderProgram, vertexShader);
    glAttachShader(shaderProgram, fragmentShader);

    glLinkProgram(shaderProgram);

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    GLint success = 0;
    glGetProgramiv(shaderProgram, GL_LINK_STATUS, &success);

    if (!success)
    {
        char infoLog[1024];
        glGetProgramInfoLog(
            shaderProgram,
            sizeof(infoLog),
            nullptr,
            infoLog
        );

        std::cout << "Failed to link line shader program:\n"
                  << infoLog
                  << std::endl;

        glDeleteProgram(shaderProgram);
        shaderProgram = 0;

        return false;
    }

    return true;
}

bool Float3Renderer::compileShader(GLuint shader, const char* source)
{
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    GLint success = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);

    if (!success)
    {
        char infoLog[1024];
        glGetShaderInfoLog(
            shader,
            sizeof(infoLog),
            nullptr,
            infoLog
        );

        std::cout << "Failed to compile line shader:\n"
                  << infoLog
                  << std::endl;

        return false;
    }

    return true;
}

bool Float3Renderer::createFloat3AttributeBuffer(
    const std::vector<int>& shaderAttributeLocations
)
{
    if (shaderAttributeLocations.empty())
    {
        std::cout << "Cannot create attribute buffer with no attributes\n";
        return false;
    }

    /*
        If this renderer already has a buffer, delete it before creating
        a new one. This prevents leaking the old VAO/VBOs.
    */
    deleteBuffer();

    GLuint vao = 0;
    glGenVertexArrays(1, &vao);

    if (vao == 0)
    {
        std::cout << "VAO could not be generated\n";
        return false;
    }

    std::vector<GLuint> vbos(shaderAttributeLocations.size(), 0);

    glGenBuffers(
        static_cast<GLsizei>(vbos.size()),
        vbos.data()
    );

    for (GLuint vbo : vbos)
    {
        if (vbo == 0)
        {
            std::cout << "One or more VBOs could not be generated\n";

            for (GLuint createdVbo : vbos)
            {
                if (createdVbo != 0)
                {
                    glDeleteBuffers(1, &createdVbo);
                }
            }

            glDeleteVertexArrays(1, &vao);

            return false;
        }
    }

    glBindVertexArray(vao);

    for (std::size_t i = 0; i < shaderAttributeLocations.size(); ++i)
    {
        const int attributeLocation = shaderAttributeLocations[i];
        const GLuint vbo = vbos[i];

        glBindBuffer(GL_ARRAY_BUFFER, vbo);

        glEnableVertexAttribArray(attributeLocation);

        glVertexAttribPointer(
            attributeLocation,
            3,
            GL_FLOAT,
            GL_FALSE,
            sizeof(float3),
            reinterpret_cast<void*>(0)
        );
    }

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);

    buffer.vao = vao;
    buffer.vbos = std::move(vbos);

    return true;
}

bool Float3Renderer::uploadFloat3Data(
    int vboIndex,
    const float3* data,
    int count
)
{
    if (!isValidBuffer())
    {
        std::cout << "Attribute buffer has not been created\n";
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

    if (!isValidVboIndex(buffer, vboIndex))
    {
        return false;
    }

    const GLuint vbo = buffer.vbos[static_cast<std::size_t>(vboIndex)];

    glBindBuffer(GL_ARRAY_BUFFER, vbo);

    glBufferData(
        GL_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(sizeof(float3) * count),
        data,
        GL_DYNAMIC_DRAW
    );

    glBindBuffer(GL_ARRAY_BUFFER, 0);

    return true;
}

bool Float3Renderer::beginRender()
{
    if (!isValidShaderProgram())
    {
        std::cout << "Shader program has not been created\n";
        return false;
    }

    if (!isValidBuffer())
    {
        std::cout << "Attribute buffer has not been created\n";
        return false;
    }

    glUseProgram(shaderProgram);
    glBindVertexArray(buffer.vao);

    return true;
}

bool Float3Renderer::endRender()
{
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glUseProgram(0);

    return true;
}

bool Float3Renderer::isValidBuffer() const
{
    return buffer.vao != 0 && !buffer.vbos.empty();
}

bool Float3Renderer::isValidShaderProgram() const
{
    return shaderProgram != 0;
}

bool Float3Renderer::isValidVboIndex(
    const PositionAttributeBuffer& buffer,
    int vboIndex
) const
{
    if (vboIndex < 0)
    {
        std::cout << "VBO index cannot be negative\n";
        return false;
    }

    if (static_cast<std::size_t>(vboIndex) >= buffer.vbos.size())
    {
        std::cout << "VBO index out of range\n";
        return false;
    }

    return true;
}