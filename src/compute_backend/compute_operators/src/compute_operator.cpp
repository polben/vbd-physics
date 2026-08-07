#include "compute_operator.h"
#include "compute_operand.h"
#include "opengl_context.h"
#include <vector>


ComputeOperator::ComputeOperator(OpenglContext* context, const std::string& shaderFileName)
{   
    this->openglContext = context;
    this->shaderFileName = shaderFileName;
    this->firstDispatch = true;
}


bool ComputeOperator::Dispatch(ComputeBufferManager* bufferManager, const ComputeOperand& operand)
{
    ActivateContext active(openglContext);

    if(firstDispatch){
        firstDispatch = false;

        if(!loadShaderByName(shaderFileName)){
            std::cerr << "could not load shader file: " << shaderFileName << std::endl;
            dispatchable = false;
        }else{
            dispatchable = true;
        }

    }

    if(!dispatchable){
        std::cerr << "cannot dispatch compute operator" << std::endl;
        return false;
    }

    
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);


    for (std::size_t i = 0; i < operand.bufferNames.size(); i++)
    {
        const std::string& bindingBufferName = operand.bufferNames[i];

        GLuint bindingBufferId = 0;

        if (!bufferManager->getBufferId(bindingBufferName, bindingBufferId))
        {
            std::cerr << bindingBufferName
                        << " does not exist." << std::endl;
            dispatchable = false;
            return false;
        }

        glBindBufferBase(
            GL_SHADER_STORAGE_BUFFER,
            static_cast<GLuint>(i),
            bindingBufferId
        );
    }

    glUseProgram(m_program);


    for (const Uniform& uniform : operand.uniforms)
    {
        GLuint location = glGetUniformLocation(
            m_program,
            uniform.name.c_str()
        );

        if(location == -1){
            std::cerr << "uniform: " << uniform.name << " was not found in shader code" << std::endl;
            glUseProgram(0);
            dispatchable = false;
            return false;
        }

        switch (uniform.GetType())
        {
            case UniformType::INT:
                glUniform1i(location, uniform.intValue);
                break;

            case UniformType::FLOAT:
                glUniform1f(location, uniform.floatValue);
                break;

            case UniformType::FLOAT3:
                glUniform3f(
                    location,
                    uniform.float3Value.x,
                    uniform.float3Value.y,
                    uniform.float3Value.z
                );
                break;

            default:
                std::cerr << "Unkown uniform type" << std::endl;
                glUseProgram(0);
                dispatchable = false;
                return false;
        }
    }

    int groupSize = shaderParser.getLocalSizeX();

    const unsigned int groupCount =
            (operand.numThreads + groupSize - 1) / groupSize;
            
    glDispatchCompute(groupCount, 1, 1);


    glMemoryBarrier(
        GL_SHADER_STORAGE_BARRIER_BIT |
        GL_BUFFER_UPDATE_BARRIER_BIT
    );

    glUseProgram(0);

    return true;

}


bool ComputeOperator::loadShaderByName(std::string& shaderFileName){
    std::string operatorShaderName = shaderFileName;

    std::string shaderCode;

    if (!TextReader::readTextFile(operatorShaderName, shaderCode))
    {
        return false;
    }

    if (shaderCode.empty())
    {
        std::cerr << "Compute shader file is empty or missing: "
                    << operatorShaderName << std::endl;
        return false;
    }

    const char* sourcePtr = shaderCode.c_str();

    GLuint shader = glCreateShader(GL_COMPUTE_SHADER);
    glShaderSource(shader, 1, &sourcePtr, nullptr);
    glCompileShader(shader);

    if (!checkShader(shader, operatorShaderName))
    {
        glDeleteShader(shader);
        return false;
    }

    m_program = glCreateProgram();
    glAttachShader(m_program, shader);
    glLinkProgram(m_program);

    glDeleteShader(shader);

    if (!checkProgram(m_program, operatorShaderName))
    {
        if (m_program != 0)
        {
            glDeleteProgram(m_program);
            m_program = 0;
        }
        return false;
    }

    return true;

}

bool ComputeOperator::checkShader(GLuint shader, const std::string& path)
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

bool ComputeOperator::checkProgram(GLuint program, const std::string& path)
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