#pragma once

#include <vector>

#include "scalars_math.h"
#include "opengl_context.h"
#include "opengl_shader.h"

class ComputeBackend : public OpenglContext
{
public:
    ComputeBackend() : OpenglContext()
    {
        
        resetTestScene();

        
        m_computeShader.loadFromFile("src/compute_backend/shaders/particle_update.comp");

        createBuffers();
        uploadBuffers();
    }

    ~ComputeBackend()
    {
        releaseBuffers();
    }

    ComputeBackend(const ComputeBackend&) = delete;
    ComputeBackend& operator=(const ComputeBackend&) = delete;

    void resetTestScene()
    {
        m_positions.clear();
        m_velocities.clear();
        m_radii.clear();

        addParticle(float3(-2.0f, 0.0f, 0.0f), float3( 1.2f,  0.7f, 0.0f), 0.15f);
        addParticle(float3( 0.0f, 0.0f, 0.0f), float3(-0.8f,  1.1f, 0.0f), 0.20f);
        addParticle(float3( 2.0f, 0.0f, 0.0f), float3( 0.6f, -1.0f, 0.0f), 0.25f);
        addParticle(float3(-1.0f, 1.0f, 0.0f), float3( 1.6f,  0.2f, 0.0f), 0.18f);
        addParticle(float3( 1.0f, 1.0f, 0.0f), float3(-1.3f,  0.4f, 0.0f), 0.18f);
    }

    void addParticle(const float3& position, const float3& velocity, float radius)
    {
        m_positions.push_back(position);
        m_velocities.push_back(velocity);
        m_radii.push_back(radius);
    }

    int contextUpdate(float deltaTime) override
    {
        if (m_positions.empty())
        {
            return 1;
        }

        std::cout << deltaTime << std::endl;
        runComputeShader(deltaTime);
        downloadPositions();

        return 0;
    }

    const std::vector<float3>& getPositions() const
    {
        return m_positions;
    }

    const std::vector<float>& getRadii() const
    {
        return m_radii;
    }

    size_t getParticleCount() const
    {
        return m_positions.size();
    }

private:
    std::vector<float3> m_positions;
    std::vector<float3> m_velocities;
    std::vector<float> m_radii;

    GLuint m_positionBuffer = 0;
    GLuint m_velocityBuffer = 0;

    OpenGLComputeShader m_computeShader;

    float3 m_minBounds = float3(-5.0f, -3.0f, -5.0f);
    float3 m_maxBounds = float3( 5.0f,  3.0f,  5.0f);
    float3 m_gravity   = float3( 0.0f, -2.0f,  0.0f);

    float m_bounciness = 0.85f;

    void createBuffers()
    {
        glGenBuffers(1, &m_positionBuffer);
        glGenBuffers(1, &m_velocityBuffer);
    }

    void uploadBuffers()
    {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, m_positionBuffer);
        glBufferData(
            GL_SHADER_STORAGE_BUFFER,
            static_cast<GLsizeiptr>(m_positions.size() * sizeof(float3)),
            m_positions.data(),
            GL_DYNAMIC_COPY
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, m_velocityBuffer);
        glBufferData(
            GL_SHADER_STORAGE_BUFFER,
            static_cast<GLsizeiptr>(m_velocities.size() * sizeof(float3)),
            m_velocities.data(),
            GL_DYNAMIC_COPY
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    }

    void runComputeShader(float deltaTime)
    {
        constexpr unsigned int localSize = 256;

        const unsigned int particleCount =
            static_cast<unsigned int>(m_positions.size());

        const unsigned int groupCount =
            (particleCount + localSize - 1) / localSize;

        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, m_positionBuffer);
        glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, m_velocityBuffer);

        m_computeShader.use();

        m_computeShader.setFloat("u_deltaTime", deltaTime);
        m_computeShader.setUInt("u_particleCount", particleCount);

        m_computeShader.setVec3("u_minBounds", m_minBounds);
        m_computeShader.setVec3("u_maxBounds", m_maxBounds);
        m_computeShader.setVec3("u_gravity", m_gravity);

        m_computeShader.setFloat("u_bounciness", m_bounciness);

        m_computeShader.dispatch(groupCount);

        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT);
    }

    void downloadPositions()
    {
        glBindBuffer(GL_SHADER_STORAGE_BUFFER, m_positionBuffer);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            static_cast<GLsizeiptr>(m_positions.size() * sizeof(float3)),
            m_positions.data()
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    }

    void releaseBuffers()
    {
        if (m_positionBuffer != 0)
        {
            glDeleteBuffers(1, &m_positionBuffer);
            m_positionBuffer = 0;
        }

        if (m_velocityBuffer != 0)
        {
            glDeleteBuffers(1, &m_velocityBuffer);
            m_velocityBuffer = 0;
        }
    }
};