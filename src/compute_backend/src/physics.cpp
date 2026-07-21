#include "physics.h"

#include "compute_shader.h"
#include "fem_uploader.h"
#include "scalars_math.h"
#include <memory>
#include <string>
#include <vector>

Physics::Physics(Application* app)
    : OpenglContext(app),
        bufferManager(this)
{
    bufferManager.addBuffer(std::string(FemUploader::POSITION_BUFFER));
    bufferManager.addBuffer(std::string(FemUploader::VELOCITY_BUFFER));
    bufferManager.addBuffer(std::string(FemUploader::INFO_BUFFER));
    bufferManager.addBuffer(std::string(FemUploader::DISTANCE_BUFFER));
    bufferManager.addBuffer(std::string(FemUploader::FLOAT4_DELTA_BUFFER));

    gravityShader = std::make_unique<ComputeShader>(
        "gravity_velocity.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::VELOCITY_BUFFER),
            std::string(FemUploader::INFO_BUFFER)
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
            std::string(FemUploader::POSITION_BUFFER),
            std::string(FemUploader::VELOCITY_BUFFER),
            std::string(FemUploader::INFO_BUFFER)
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
            std::string(FemUploader::POSITION_BUFFER),
            std::string(FemUploader::VELOCITY_BUFFER),
            std::string(FemUploader::INFO_BUFFER)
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
            std::string(FemUploader::POSITION_BUFFER),
            std::string(FemUploader::VELOCITY_BUFFER),
            std::string(FemUploader::INFO_BUFFER)
        },
        std::vector<std::string>{
            "particleCount",
            "deltaTime",
            "subSteps",
            "eps"
        }
    );

    /*
    distanceShader = std::make_unique<ComputeShader>(
        "distance_constraints.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::POSITION_BUFFER),
            std::string(FemUploader::VELOCITY_BUFFER),
            std::string(FemUploader::INFO_BUFFER),
            std::string(FemUploader::DISTANCE_BUFFER),
            std::string(FemUploader::FLOAT4_DELTA_BUFFER)
        },
        std::vector<std::string>{

        }
    );
    */
}

   

bool Physics::progress(float progressDelta, int subSteps, aabb& bounds)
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

        
        /*for(bodyid& body: managedBodies){
            const int distanceCount = body.DistanceCount();

            if(distanceCount < 0){
                continue;
            }

            distanceShader->dispatch(
                distanceCount, 
                {}
            );
        }*/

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

int Physics::contextUpdate(float deltaTime)
{
    return 0;
}

std::vector<float3> Physics::getPositions()
{
    std::vector<float3> positions;
    bufferManager.getData(std::string(FemUploader::POSITION_BUFFER), positions);
    return positions;
}

std::vector<float3> Physics::getVelocities()
{
    std::vector<float3> velocities;
    bufferManager.getData(std::string(FemUploader::VELOCITY_BUFFER), velocities);
    return velocities;
}

std::vector<particleinfo> Physics::GetInfos()
{
    std::vector<particleinfo> particleInfos;
    bufferManager.getData(std::string(FemUploader::INFO_BUFFER), particleInfos);
    return particleInfos;
}

bool Physics::AddBody(FemData* data){
    bodyid bodyid = FemUploader::Upload(data, this, &bufferManager);

    if(bodyid.IsNull()){
        std::cerr << "Failed to upload body" << std::endl;
        return false;
    }else{
        return true;
    }
}

int Physics::GetBodyCount(){
    return managedBodies.size();
}

std::vector<bodyid>& Physics::GetManagedBodies() {
    return managedBodies;
}

int Physics::getTotalParticleCount() const
{
    int count = 0;

    for (const bodyid& body : managedBodies)
    {
        count += body.ParticleCount();
    }

    return count;
}