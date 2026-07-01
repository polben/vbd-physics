#pragma once

#include "compute_buffer_manager.h"
#include "activate_context.h"
#include "compute_shader.h"
#include "opengl_context.h"
#include "scalars_math.h"

#include <iostream>
#include <memory>
#include <string>
#include <vector>

class Simulation : public OpenglContext
{
private:
    std::unique_ptr<ComputeShader> gravityShader;
    std::unique_ptr<ComputeShader> integratePositionsShader;
    std::unique_ptr<ComputeShader> boundsConstraintShader;
    std::unique_ptr<ComputeShader> particleCollisionShader;

    std::string POSITION_BUFFER = "positions";
    std::string VELOCITY_BUFFER = "velocities";
    std::string PINFO_BUFFER    = "particleInfos";

    std::vector<bodyid> managedBodies;

    ComputeBufferManager bufferManager;

public:
    Simulation()
        : OpenglContext(),
          bufferManager(this)
    {
        bufferManager.addBuffer(POSITION_BUFFER);
        bufferManager.addBuffer(VELOCITY_BUFFER);
        bufferManager.addBuffer(PINFO_BUFFER);

        gravityShader = std::make_unique<ComputeShader>(
            "gravity_velocity.comp",
            this,
            bufferManager,
            std::vector<std::string>{
                VELOCITY_BUFFER,
                PINFO_BUFFER
            },
            std::vector<std::string>{
                "deltaTime",
                "subSteps",
                "bodyParticleStart",
                "bodyParticleEnd"
            }
        );

        integratePositionsShader = std::make_unique<ComputeShader>(
            "integrate_positions.comp",
            this,
            bufferManager,
            std::vector<std::string>{
                POSITION_BUFFER,
                VELOCITY_BUFFER,
                PINFO_BUFFER
            },
            std::vector<std::string>{
                "deltaTime",
                "subSteps",
                "bodyParticleStart",
                "bodyParticleEnd"
            }
        );

        boundsConstraintShader = std::make_unique<ComputeShader>(
            "constraint_bounds.comp",
            this,
            bufferManager,
            std::vector<std::string>{
                POSITION_BUFFER,
                VELOCITY_BUFFER,
                PINFO_BUFFER
            },
            std::vector<std::string>{
                "deltaTime",
                "subSteps",
                "bodyParticleStart",
                "bodyParticleEnd",
                "boundsMin",
                "boundsMax",
                "restitution",
                "friction",
                "eps"
            }
        );
        particleCollisionShader = std::make_unique<ComputeShader>(
            "particle_collision_velocity.comp",
            this,
            bufferManager,
            std::vector<std::string>{
                POSITION_BUFFER,
                VELOCITY_BUFFER,
                PINFO_BUFFER
            },
            std::vector<std::string>{
                "particleCount",
                "deltaTime",
                "subSteps",
                "restitution",
                "friction",
                "eps"
            }
        );
    }

   

    bool progress(float progressDelta, int subSteps, aabb& bounds)
{
    if (progressDelta <= 0.0f)
    {
        return true;
    }

    if (subSteps <= 0)
    {
        std::cerr << "Simulation::progress failed: subSteps must be positive." << std::endl;
        return false;
    }

    ActivateContext active(this);

    const int totalParticleCount = getTotalParticleCount();

    if (totalParticleCount <= 0)
    {
        return true;
    }

    for(int i = 0; i < subSteps; i++){
        // 1. Gravity updates velocity.
        for (bodyid& body : managedBodies)
        {
            const int bodyParticleCount = body.ParticleCount();

            if (bodyParticleCount <= 0)
            {
                continue;
            }

            gravityShader->dispatch(
                bodyParticleCount,
                {
                    {"deltaTime", progressDelta},
                    {"subSteps", subSteps},
                    {"bodyParticleStart", body.particleRange.x},
                    {"bodyParticleEnd", body.particleRange.y}
                }
            );
        }

        

        // 3. Bounds collision updates velocity.
        for (bodyid& body : managedBodies)
        {
            const int bodyParticleCount = body.ParticleCount();

            if (bodyParticleCount <= 0)
            {
                continue;
            }

            boundsConstraintShader->dispatch(
                bodyParticleCount,
                {
                    {"deltaTime", progressDelta},
                    {"subSteps", subSteps},
                    {"bodyParticleStart", body.particleRange.x},
                    {"bodyParticleEnd", body.particleRange.y},
                    {"boundsMin", bounds.min},
                    {"boundsMax", bounds.max},
                    {"restitution", 0.0f},
                    {"friction", 1.0f},
                    {"eps", 0.000001f}
                }
            );
        }

        // 2. Particle-particle collision updates velocity.
        particleCollisionShader->dispatch(
            totalParticleCount,
            {
                {"particleCount", totalParticleCount},
                {"deltaTime", progressDelta},
                {"subSteps", subSteps},
                {"restitution", 0.0f},
                {"friction", 1.0f},
                {"eps", 0.000001f}
            }
        );

        // 4. Integrate final velocity into position.
        for (bodyid& body : managedBodies)
        {
            const int bodyParticleCount = body.ParticleCount();

            if (bodyParticleCount <= 0)
            {
                continue;
            }

            integratePositionsShader->dispatch(
                bodyParticleCount,
                {
                    {"deltaTime", progressDelta},
                    {"subSteps", subSteps},
                    {"bodyParticleStart", body.particleRange.x},
                    {"bodyParticleEnd", body.particleRange.y}
                }
            );
        }
    }

    return true;
}

    int contextUpdate(float deltaTime) override
    {
        return 0;
    }

    std::vector<float3> getPositions()
    {
        std::vector<float3> positions;
        bufferManager.getData(POSITION_BUFFER, positions);
        return positions;
    }

    std::vector<float3> getVelocities()
    {
        std::vector<float3> velocities;
        bufferManager.getData(VELOCITY_BUFFER, velocities);
        return velocities;
    }

    std::vector<particleinfo> getPInfos()
    {
        std::vector<particleinfo> particleInfos;
        bufferManager.getData(PINFO_BUFFER, particleInfos);
        return particleInfos;
    }

bool addBody(
    int gridX = 10,
    int gridY = 10,
    int gridZ = 10,
    float spacing = 0.15f,
    float radius = 0.06f,
    float mass = 1.0f,
    const float3& origin = float3(0.0f, 2.0f, 0.0f),
    const float3& rotationDegrees = float3(30.0f, -100, -34.3f),
    const float3& initialVelocity = float3(1.0f, 1.0f, 1.0f) * 2.0f
)
{
    if (gridX <= 0 || gridY <= 0 || gridZ <= 0)
    {
        std::cerr << "addBody failed: grid dimensions must be positive." << std::endl;
        return false;
    }

    ActivateContext active(this);

    std::vector<float3> positions;
    std::vector<float3> velocities;
    std::vector<particleinfo> particleInfos;

    bufferManager.getData(POSITION_BUFFER, positions);
    bufferManager.getData(VELOCITY_BUFFER, velocities);
    bufferManager.getData(PINFO_BUFFER, particleInfos);

    if (positions.size() != velocities.size() || positions.size() != particleInfos.size())
    {
        std::cerr
            << "addBody failed: buffer size mismatch. "
            << "positions=" << positions.size()
            << ", velocities=" << velocities.size()
            << ", particleInfos=" << particleInfos.size()
            << std::endl;
        return false;
    }

    constexpr float DegToRad = 3.14159265358979323846f / 180.0f;

    const float3 rotationRadians = rotationDegrees * DegToRad;

    const quaternion rotX = quaternion::fromAxisAngle(float3::X, rotationRadians.x);
    const quaternion rotY = quaternion::fromAxisAngle(float3::Y, rotationRadians.y);
    const quaternion rotZ = quaternion::fromAxisAngle(float3::Z, rotationRadians.z);

    // Applies X, then Y, then Z rotation.
    const quaternion rotation = quaternion::normalizeSafe(rotZ * rotY * rotX);

    // Interpret initialVelocity as body-local, then rotate it into world space.
    const float3 worldInitialVelocity = quaternion::rotate(rotation, initialVelocity);

    const int bodyIndex = static_cast<int>(managedBodies.size());

    const int particleStart = static_cast<int>(positions.size());
    const int particleCount = gridX * gridY * gridZ;
    const int particleEnd   = particleStart + particleCount;

    bodyid result;
    result.bodyNumber = bodyIndex;
    result.particleRange = int2(particleStart, particleEnd);

    result.distanceRange = int2(0, 0);
    result.volumeRange   = int2(0, 0);

    positions.reserve(positions.size() + particleCount);
    velocities.reserve(velocities.size() + particleCount);
    particleInfos.reserve(particleInfos.size() + particleCount);

    const float3 gridCenterOffset(
        0.5f * spacing * static_cast<float>(gridX - 1),
        0.5f * spacing * static_cast<float>(gridY - 1),
        0.5f * spacing * static_cast<float>(gridZ - 1)
    );

    for (int z = 0; z < gridZ; ++z)
    {
        for (int y = 0; y < gridY; ++y)
        {
            for (int x = 0; x < gridX; ++x)
            {
                const float3 localPosition(
                    static_cast<float>(x) * spacing,
                    static_cast<float>(y) * spacing,
                    static_cast<float>(z) * spacing
                );

                const float3 centeredLocalPosition = localPosition - gridCenterOffset;

                // Rotate local rest/grid position into world orientation.
                const float3 rotatedLocalPosition = quaternion::rotate(rotation, centeredLocalPosition);
                const float3 worldPosition = origin + rotatedLocalPosition;

                particleinfo info;
                info.SetRadius(radius);
                info.SetMass(mass);
                info.SetBodyIndex(bodyIndex);

                // Keep locality in body-local space, not rotated world space.
                info.locality = centeredLocalPosition;

                info.SetDynamic(true);
                info.SetVisible(true);
                info.SetSurface(false);
                info.SetSelected(false);

                positions.push_back(worldPosition);
                velocities.push_back(worldInitialVelocity);
                particleInfos.push_back(info);
            }
        }
    }

    bufferManager.setData(POSITION_BUFFER, positions);
    bufferManager.setData(VELOCITY_BUFFER, velocities);
    bufferManager.setData(PINFO_BUFFER, particleInfos);

    managedBodies.push_back(result);

    std::cout
        << "Added body " << bodyIndex
        << " particles=[" << particleStart << ", " << particleEnd << ")"
        << " count=" << particleCount
        << " rotationDegrees=("
        << rotationDegrees.x << ", "
        << rotationDegrees.y << ", "
        << rotationDegrees.z << ")"
        << " initialVelocity=("
        << worldInitialVelocity.x << ", "
        << worldInitialVelocity.y << ", "
        << worldInitialVelocity.z << ")"
        << std::endl;

    return true;
}

    int getTotalParticleCount() const
    {
        int count = 0;

        for (const bodyid& body : managedBodies)
        {
            count += body.ParticleCount();
        }

        return count;
    }
};