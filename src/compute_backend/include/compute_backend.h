#pragma once

#include <memory>
#include <vector>
#include <iostream>

#include <glad/gl.h>

#include "activate_context.h"
#include "compute_buffer_manager.h"
#include "compute_shader.h"
#include "scalars_math.h"
#include "opengl_context.h"

class ComputeBackend : public OpenglContext
{
public:
    ComputeBufferManager bufferManager;

    std::unique_ptr<ComputeShader> positionShader;


    ComputeBackend()
        :
        OpenglContext(),
        bufferManager(this)
    {
        resetTestScene();

        bufferManager.addBuffer("positions");
        bufferManager.addBuffer("velocities");
        bufferManager.addBuffer("radii");

        positionShader = std::make_unique<ComputeShader>(
            "particle_update.comp",
            this,
            bufferManager,
            std::vector<std::string>{
                "positions",
                "velocities",
                "radii"
            },
            std::vector<std::string>{
                "u_deltaTime",
                "u_particleCount",
                "u_minBounds",
                "u_maxBounds",
                "u_gravity",
                "u_bounciness"
            }
        );

        uploadParticleBuffers();
    }

    ComputeBackend(const ComputeBackend&) = delete;
    ComputeBackend& operator=(const ComputeBackend&) = delete;

    void resetTestScene()
    {
        m_positions.clear();
        m_velocities.clear();
        m_radii.clear();

        const int columns = 3;
        const int rows = 3;

        const float spacing = 0.55f;
        const float startX = -2.0f;
        const float startY = -1.0f;

        for (int y = 0; y < rows; ++y)
        {
            for (int x = 0; x < columns; ++x)
            {
                float px = startX + static_cast<float>(x) * spacing;
                float py = startY + static_cast<float>(y) * spacing;

                float vx = (x % 2 == 0) ? 1.2f : -1.2f;
                float vy = (y % 2 == 0) ? 0.8f : -0.8f;

                addParticle(
                    float3(px, py, 0.0f),
                    float3(vx, vy, 0.0f),
                    0.18f
                );
            }
        }

        // A few larger particles to make collisions easier to see.
        addParticle(float3(-3.0f,  1.5f, 0.0f), float3( 1.8f, -0.3f, 0.0f), 0.35f);
        addParticle(float3( 3.0f,  1.2f, 0.0f), float3(-1.8f, -0.2f, 0.0f), 0.35f);
        addParticle(float3( 0.0f, -2.0f, 0.0f), float3( 0.0f,  1.5f, 0.0f), 0.30f);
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

        runComputeShader(deltaTime);

        bufferManager.getData("positions", m_positions);
        bufferManager.getData("velocities", m_velocities);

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

    float3 m_minBounds = float3(-5.0f, -3.0f, -5.0f);
    float3 m_maxBounds = float3( 5.0f,  3.0f,  5.0f);
    float3 m_gravity   = float3( 0.0f, -2.0f,  0.0f);

    float m_bounciness = 1.0f;

private:
    void uploadParticleBuffers()
    {
        bufferManager.setData("positions", m_positions);
        bufferManager.setData("velocities", m_velocities);
        bufferManager.setData("radii", m_radii);
    }

    void runComputeShader(float deltaTime)
    {
        if (!positionShader)
        {
            std::cerr << "positionShader is null." << std::endl;
            return;
        }

        const unsigned int particleCount =
            static_cast<unsigned int>(m_positions.size());

        

        positionShader->dispatch(
            static_cast<int>(particleCount),
            {
                {"u_deltaTime", deltaTime},
                {"u_particleCount", particleCount},
                {"u_minBounds", m_minBounds},
                {"u_maxBounds", m_maxBounds},
                {"u_gravity", m_gravity},
                {"u_bounciness", m_bounciness}
            }
        );

    }
};