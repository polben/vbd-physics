#include "float3_renderer.h"

#include <iostream>

Float3Renderer::Float3Renderer()
{
    initialized = false;
}

Float3Renderer::~Float3Renderer()
{
    /*
        Do not call release() here because release() calls onRelease(),
        which is virtual. Avoid calling virtual functions from destructors.
    */
    deleteShaderProgram();
    deleteBuffer();
}

bool Float3Renderer::init()
{
    release();

    initialized = onInit();

    if (!initialized)
    {
        std::cout << "Failed to initialize renderer\n";

        /*
            If onInit() partially created resources before failing,
            clean them here.
        */
        deleteShaderProgram();
        deleteBuffer();

        return false;
    }

    return true;
}

void Float3Renderer::release()
{
    const bool wasInitialized = initialized;

    initialized = false;

    if (wasInitialized)
    {
        onRelease();
    }

    deleteShaderProgram();
    deleteBuffer();
}

bool Float3Renderer::render(Camera& camera)
{
    if (!initialized)
    {
        std::cout << "Cannot render, renderer not initialized\n";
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

bool Float3Renderer::createBufferFromElementSizes(
    const std::vector<std::size_t>& elementSizes
)
{
    if (elementSizes.empty())
    {
        std::cout << "Cannot create SSBO buffer with no element types\n";
        return false;
    }

    for (std::size_t elementSize : elementSizes)
    {
        if (elementSize == 0)
        {
            std::cout << "Cannot create SSBO with zero-sized element\n";
            return false;
        }
    }

    deleteBuffer();

    GLuint vao = 0;
    glGenVertexArrays(1, &vao);

    if (vao == 0)
    {
        std::cout << "VAO could not be generated\n";
        return false;
    }

    /*
        Bind once so the VAO is initialized.
        It intentionally has no vertex attributes.
    */
    glBindVertexArray(vao);
    glBindVertexArray(0);

    std::vector<GLuint> ids(elementSizes.size(), 0);

    glGenBuffers(
        static_cast<GLsizei>(ids.size()),
        ids.data()
    );

    for (GLuint id : ids)
    {
        if (id == 0)
        {
            std::cout << "One or more SSBOs could not be generated\n";

            for (GLuint createdId : ids)
            {
                if (createdId != 0)
                {
                    glDeleteBuffers(1, &createdId);
                }
            }

            glDeleteVertexArrays(1, &vao);

            return false;
        }
    }

    std::vector<SSBO> ssbos;
    ssbos.reserve(elementSizes.size());

    for (std::size_t i = 0; i < elementSizes.size(); ++i)
    {
        const GLuint id = ids[i];
        const GLuint binding = static_cast<GLuint>(i);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, id);

        /*
            No storage allocated here.
            Storage is allocated later by uploadBufferData<T>().
        */

        glBindBufferBase(
            GL_SHADER_STORAGE_BUFFER,
            binding,
            id
        );

        SSBO ssbo;
        ssbo.id = id;
        ssbo.binding = binding;
        ssbo.elementSize = elementSizes[i];
        ssbo.elementCount = 0;
        ssbo.byteSize = 0;

        ssbos.push_back(ssbo);
    }

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

    buffer.vao = vao;
    buffer.ssbos = std::move(ssbos);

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
        std::cout << "SSBO buffer has not been created\n";
        return false;
    }

    glUseProgram(shaderProgram);
    glBindVertexArray(buffer.vao);

    /*
        Rebind before rendering in case another renderer changed the
        GL_SHADER_STORAGE_BUFFER binding points.
    */
    for (const SSBO& ssbo : buffer.ssbos)
    {
        glBindBufferBase(
            GL_SHADER_STORAGE_BUFFER,
            ssbo.binding,
            ssbo.id
        );
    }

    return true;
}

bool Float3Renderer::endRender()
{
    glBindVertexArray(0);
    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    glUseProgram(0);

    return true;
}

bool Float3Renderer::setMat4Uniform(
    const char* uniformName,
    const float* matrixData
)
{
    /*
        This assumes beginRender() has already called glUseProgram().
    */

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

bool Float3Renderer::setShaderProgram(
    const char* vertexShaderText,
    const char* fragmentShaderText
)
{
    if (vertexShaderText == nullptr)
    {
        std::cout << "Vertex shader text cannot be nullptr\n";
        return false;
    }

    if (fragmentShaderText == nullptr)
    {
        std::cout << "Fragment shader text cannot be nullptr\n";
        return false;
    }

    deleteShaderProgram();

    GLuint vertexShader = glCreateShader(GL_VERTEX_SHADER);
    GLuint fragmentShader = glCreateShader(GL_FRAGMENT_SHADER);

    if (vertexShader == 0 || fragmentShader == 0)
    {
        std::cout << "Failed to create shaders\n";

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

    GLuint newShaderProgram = glCreateProgram();

    if (newShaderProgram == 0)
    {
        std::cout << "Failed to create shader program\n";

        glDeleteShader(vertexShader);
        glDeleteShader(fragmentShader);

        return false;
    }

    glAttachShader(newShaderProgram, vertexShader);
    glAttachShader(newShaderProgram, fragmentShader);

    glLinkProgram(newShaderProgram);

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    GLint success = 0;
    glGetProgramiv(
        newShaderProgram,
        GL_LINK_STATUS,
        &success
    );

    if (!success)
    {
        char infoLog[1024];

        glGetProgramInfoLog(
            newShaderProgram,
            sizeof(infoLog),
            nullptr,
            infoLog
        );

        std::cout << "Failed to link shader program:\n"
                  << infoLog
                  << '\n';

        glDeleteProgram(newShaderProgram);

        return false;
    }

    shaderProgram = newShaderProgram;

    return true;
}

bool Float3Renderer::compileShader(
    GLuint shader,
    const char* source
)
{
    if (shader == 0)
    {
        std::cout << "Shader handle is invalid\n";
        return false;
    }

    if (source == nullptr)
    {
        std::cout << "Shader source cannot be nullptr\n";
        return false;
    }

    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    GLint success = 0;

    glGetShaderiv(
        shader,
        GL_COMPILE_STATUS,
        &success
    );

    if (!success)
    {
        char infoLog[1024];

        glGetShaderInfoLog(
            shader,
            sizeof(infoLog),
            nullptr,
            infoLog
        );

        std::cout << "Failed to compile shader:\n"
                  << infoLog
                  << '\n';

        return false;
    }

    return true;
}

void Float3Renderer::deleteShaderProgram()
{
    if (shaderProgram != 0)
    {
        glDeleteProgram(shaderProgram);
        shaderProgram = 0;
    }
}

void Float3Renderer::deleteBuffer()
{
    if (!buffer.ssbos.empty())
    {
        std::vector<GLuint> ids;
        ids.reserve(buffer.ssbos.size());

        for (const SSBO& ssbo : buffer.ssbos)
        {
            if (ssbo.id != 0)
            {
                ids.push_back(ssbo.id);
            }
        }

        if (!ids.empty())
        {
            glDeleteBuffers(
                static_cast<GLsizei>(ids.size()),
                ids.data()
            );
        }

        buffer.ssbos.clear();
    }

    if (buffer.vao != 0)
    {
        glDeleteVertexArrays(1, &buffer.vao);
        buffer.vao = 0;
    }
}

bool Float3Renderer::isValidBuffer() const
{
    return buffer.vao != 0 && !buffer.ssbos.empty();
}

bool Float3Renderer::isValidShaderProgram() const
{
    return shaderProgram != 0;
}

bool Float3Renderer::isValidSsboIndex(
    const RendererBuffer& buffer,
    int ssboIndex
) const
{
    if (ssboIndex < 0)
    {
        std::cout << "SSBO index cannot be negative\n";
        return false;
    }

    if (static_cast<std::size_t>(ssboIndex) >= buffer.ssbos.size())
    {
        std::cout << "SSBO index out of range\n";
        return false;
    }

    return true;
}