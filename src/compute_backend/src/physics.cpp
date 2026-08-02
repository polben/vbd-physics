#include "physics.h"

#include "compute_shader.h"
#include "fem_binder.h"
#include "fem_uploader.h"
#include "graphics_data.h"
#include "mesh_widget.h"
#include "scalars_math.h"
#include "simulation_settings.h"
#include <memory>
#include <string>
#include <vector>

Physics::Physics(Application* app, Editor* editor)
    : OpenglContext(app), bufferManager(this), femBinder(std::make_unique<FemBinder>(this)), editorPointer(editor)
{
    bufferManager.addBuffer(std::string(FemUploader::FORCE_BUFFER));


    bufferManager.addBuffer(std::string(FemUploader::POSITION_BUFFER));
    bufferManager.addBuffer(std::string(FemUploader::VELOCITY_BUFFER));
    bufferManager.addBuffer(std::string(FemUploader::INFO_BUFFER));
    bufferManager.addBuffer(std::string(FemUploader::DISTANCE_BUFFER));
    bufferManager.addBuffer(std::string(FemUploader::FLOAT4_DELTA_BUFFER));


    gravityForceShader = std::make_unique<ComputeShader>(
        "gravity_force.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::FORCE_BUFFER),
            std::string(FemUploader::INFO_BUFFER)
        },
        std::vector<std::string>{
            "bodyParticleStart",
            "bodyParticleEnd"
        }
    );

    intergratePositionForceShader = std::make_unique<ComputeShader>(
        "integrate_positions_force.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::POSITION_BUFFER),
            std::string(FemUploader::VELOCITY_BUFFER),
            std::string(FemUploader::FORCE_BUFFER),
            std::string(FemUploader::INFO_BUFFER)
        },
        std::vector<std::string>{
            "deltaTime",
            "subSteps",
            "bodyParticleStart",
            "bodyParticleEnd"
        }
    );

    zeroForcesShader = std::make_unique<ComputeShader>(
        "zero_forces.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::FORCE_BUFFER)
        },
        std::vector<std::string>{
            "particleStart",
            "particleEnd"
        }
    );

    groundForceShader = std::make_unique<ComputeShader>(
        "ground_force.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::POSITION_BUFFER),
            std::string(FemUploader::VELOCITY_BUFFER),
            std::string(FemUploader::FORCE_BUFFER),
            std::string(FemUploader::INFO_BUFFER)
        },
        std::vector<std::string>{
            "bodyParticleStart",
            "bodyParticleEnd",
            "groundHeight",
            "stiffness",
            "damping"
        }
    );

    springForceShader = std::make_unique<ComputeShader>(
        "spring_force.comp",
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
            "distanceStart",
            "distanceEnd",
            "springForce",
            "springDamping"
        }
    );

    addDeltaToForceShader = std::make_unique<ComputeShader>(
        "add_delta_to_force.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::FORCE_BUFFER),
            std::string(FemUploader::FLOAT4_DELTA_BUFFER)
        },
        std::vector<std::string>{
            "particleStart",
            "particleEnd"
        }
    );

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

    collisionVelocityOverlap = std::make_unique<ComputeShader>(
        "particle_overlap_velocity.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::POSITION_BUFFER),
            std::string(FemUploader::VELOCITY_BUFFER),
            std::string(FemUploader::INFO_BUFFER),
            std::string(FemUploader::FLOAT4_DELTA_BUFFER)

        },
        std::vector<std::string>{
            "particleCount",
            "deltaTime",
            "subSteps",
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
            std::string(FemUploader::INFO_BUFFER),
            std::string(FemUploader::FLOAT4_DELTA_BUFFER)

        },
        std::vector<std::string>{
            "particleCount",
            "deltaTime",
            "subSteps",
            "eps"
        }
    );

    
    distanceShader = std::make_unique<ComputeShader>(
        "distance_velocity.comp",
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
            "deltaTime",
            "subSteps",
            "distanceStart",
            "distanceEnd"
        }
    );

    zeroDeltaShader = std::make_unique<ComputeShader>(
        "zero_deltas.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::FLOAT4_DELTA_BUFFER)
        },
        std::vector<std::string>{
            "particleStart",
            "particleEnd"
        }
    );

    collapseDeltaShader = std::make_unique<ComputeShader>(
        "collapse_deltas.comp",
        this,
        bufferManager,
        std::vector<std::string>{
            std::string(FemUploader::VELOCITY_BUFFER),
            std::string(FemUploader::FLOAT4_DELTA_BUFFER)
        },
        std::vector<std::string>{
            "particleStart",
            "particleEnd"
        }
    );
    

    
}

bool Physics::validateFrameSettings(SimulationSettings& simSettings){
    if (simSettings.deltaTime <= 0.0f)
    {
        std::cerr << "Delta time is smaller than 0" << std::endl;
        return false;;
    }

    if (simSettings.substeps <= 0)
    {
        std::cerr << "Simulation::progress failed: subSteps must be positive." << std::endl;
        return false;
    }


    if (getTotalParticleCount() <= 0)
    {
        std::cerr << "No particles to simulate" << std::endl;
        return false;
    }


    return true;
}


bool Physics::NewFrame(){
    if(!validateFrameSettings(simSettings)){
        return false;
    }

    ActivateContext active(this);

    for(int substep = 0; substep < simSettings.substeps; substep++){
        zeroForces();
        calculateForces(&simSettings);
        
        
        float deltaTime = simSettings.deltaTime / simSettings.substeps;
        integrate(&simSettings);
    }

    frameNumber++;
    return true;
};

void Physics::calculateForces(SimulationSettings* settings){
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
    gravity(settings);
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
    ground(settings);
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
    spring(settings);
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
    collapseForceDeltas();
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
}

void Physics::gravity(SimulationSettings* settings){
    for (bodyid& body : managedBodies)
    {
        const int bodyParticleCount = body.ParticleCount();

        if (bodyParticleCount <= 0)
        {
            continue;
        }

        gravityForceShader->dispatch(
            bodyParticleCount,
            {
                {"bodyParticleStart", body.particleRange.x},
                {"bodyParticleEnd", body.particleRange.y}
            }
        );
    }
}

void Physics::ground(SimulationSettings* settings)
{
    constexpr float groundHeight = 0.0f;
    constexpr float stiffness = 5000.0f;
    constexpr float damping = 50.0f;

    for (bodyid& body : managedBodies)
    {
        const int particleCount = body.ParticleCount();

        if (particleCount <= 0)
            continue;

        groundForceShader->dispatch(
            particleCount,
            {
                {"bodyParticleStart", body.particleRange.x},
                {"bodyParticleEnd", body.particleRange.y},
                {"groundHeight", groundHeight},
                {"stiffness", stiffness},
                {"damping", damping}
            });
    }
}

void Physics::spring(SimulationSettings*)
{
    constexpr float damping = 1.0f;
    constexpr float stiffness = 4000.0f;

    for (bodyid& body : managedBodies)
    {
        const int distanceCount = body.DistanceCount();

        if (distanceCount <= 0)
            continue;

        springForceShader->dispatch(
            distanceCount,
            {
                {"distanceStart", body.distanceRange.x},
                {"distanceEnd", body.distanceRange.y},
                {"springForce", stiffness},
                {"springDamping", damping}
            }
        );
    }
}

void Physics::zeroForces()
{
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
    for (bodyid& body : managedBodies)
    {
        const int particleCount = body.ParticleCount();

        if (particleCount <= 0)
        {
            continue;
        }

        zeroForcesShader->dispatch(
            particleCount,
            {
                {"particleStart", body.particleRange.x},
                {"particleEnd", body.particleRange.y}
            }
        );
    }

    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
}

void Physics::integrate(SimulationSettings* settings){
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
    for (bodyid& body : managedBodies)
    {
        const int bodyParticleCount = body.ParticleCount();

        if (bodyParticleCount <= 0)
        {
            continue;
        }

        intergratePositionForceShader->dispatch(
            bodyParticleCount,
            {
                {"deltaTime", settings->deltaTime},
                {"subSteps", settings->substeps},
                {"bodyParticleStart", body.particleRange.x},
                {"bodyParticleEnd", body.particleRange.y}
            }
        );
    }
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
}

void Physics::collapseForceDeltas()
{
    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

    for (bodyid& body : managedBodies)
    {
        const int particleCount = body.ParticleCount();

        if (particleCount <= 0)
            continue;

        addDeltaToForceShader->dispatch(
            particleCount,
            {
                {"particleStart", body.particleRange.x},
                {"particleEnd", body.particleRange.y}
            });
    }

    glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
}

bool Physics::progress()
{
    float progressDelta = simSettings.deltaTime;
    int subSteps = simSettings.substeps;
    aabb bounds = simSettings.bounds;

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

        /// DISTANCES
        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

        for (bodyid& body : managedBodies)
        {
            zeroDeltaShader->dispatch(
                body.ParticleCount(),
                {
                    {"particleStart", body.particleRange.x},
                    {"particleEnd", body.particleRange.y}
                });
        }

        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

        for(bodyid& body: managedBodies){
            const int distanceCount = body.DistanceCount();

            if(distanceCount <= 0){
                continue;
            }

            distanceShader->dispatch(
                distanceCount, 
                {
                    {"deltaTime", progressDelta},
                    {"subSteps", subSteps},
                    {"distanceStart", body.distanceRange.x},
                    {"distanceEnd", body.distanceRange.y}
                }
            );
        }

        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

        for (bodyid& body : managedBodies)
        {
            collapseDeltaShader->dispatch(
                body.ParticleCount(),
                {
                    {"particleStart", body.particleRange.x},
                    {"particleEnd", body.particleRange.y}
                });
        }

        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);


        // COLLISION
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
                    {"friction", 0.3f},
                    {"eps", 0.000001f}
                }
            );
        }

        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

        for (bodyid& body : managedBodies)
        {
            zeroDeltaShader->dispatch(
                body.ParticleCount(),
                {
                    {"particleStart", body.particleRange.x},
                    {"particleEnd", body.particleRange.y}
                });
        }

        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

        // 2. Particle-particle collision updates velocity.
        /*collisionVelocityOverlap->dispatch(
            totalParticleCount,
            {
                {"particleCount", totalParticleCount},
                {"deltaTime", progressDelta},
                {"subSteps", subSteps},
                {"eps", 0.000001f}
            }
        );*/

        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

        for (bodyid& body : managedBodies)
        {
            collapseDeltaShader->dispatch(
                body.ParticleCount(),
                {
                    {"particleStart", body.particleRange.x},
                    {"particleEnd", body.particleRange.y}
                });
        }

        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);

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

        glMemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
    }

    frameNumber++;

    return true;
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

bool Physics::AddBody(FemData& data, MeshWidget* meshWidget){
    bodyid bodyid = FemUploader::Upload(data, this, &bufferManager);

    

    if(bodyid.IsNull()){
        std::cerr << "Failed to upload body" << std::endl;
        return false;
    }

    if(meshWidget){
        std::cout << "mesh widget is not null" << std::endl;
        femBinder->AddMesh(bodyid, meshWidget);
    }

    return true;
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


GraphicsData Physics::GetGraphics(){
    GraphicsData g;

    std::vector<float3> positions = getPositions();
    std::vector<particleinfo> infos = GetInfos();

    for(int i = 0; i < positions.size(); i++){
        g.addCircle(positions[i], infos[i].radius);
    }
    
    return g;
}