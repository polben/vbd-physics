#pragma once

#include "compute_buffer_manager.h"
#include "activate_context.h"
#include "compute_shader.h"
#include "fem/fem_data.h"
#include "opengl_context.h"
#include "scalars_math.h"

#include <memory>
#include <vector>

class Physics : public OpenglContext
{
private:
    std::unique_ptr<ComputeShader> gravityShader;
    std::unique_ptr<ComputeShader> integratePositionsShader;
    std::unique_ptr<ComputeShader> boundsConstraintShader;
    std::unique_ptr<ComputeShader> particleCollisionShader;
    std::unique_ptr<ComputeShader> distanceShader;
    std::unique_ptr<ComputeShader> zeroDeltaShader;
    std::unique_ptr<ComputeShader> collapseDeltaShader;
    std::unique_ptr<ComputeShader> collisionVelocityOverlap;
    

    std::vector<bodyid> managedBodies;

    ComputeBufferManager bufferManager;

public:

    // Logic
    Physics(Application* app);

    bool progress(float progressDelta, int subSteps, aabb& bounds);

    int contextUpdate(float deltaTime) override;

    bool AddBody(FemData& data);

    // Accessors
    int GetBodyCount();

    std::vector<bodyid>& GetManagedBodies();

    int getTotalParticleCount() const;

    std::vector<float3> getPositions();

    std::vector<float3> getVelocities();

    std::vector<particleinfo> GetInfos();
};