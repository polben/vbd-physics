#include "fem_uploader.h"

#include "activate_context.h"
#include "opengl_context.h"
#include "physics.h"
#include <vector>

namespace FemUploader {


[[nodiscard]]
bodyid Upload(
    FemData& femData,
    Physics* physics,
    ComputeBufferManager* bufferManager)
{
    ActivateContext ctx(static_cast<OpenglContext*>(physics));


    if (!femData.HasData() || femData.IsNull())
    {
        std::cerr << "Passed data is empty" << std::endl;
        return bodyid::nullbody;
    }

    std::vector<float3> initialPositions = femData.Positions();
    std::vector<float3> initialForces = std::vector<float3>(initialPositions.size());

    std::vector<particleinfo> infos = femData.Infos();
    std::vector<distanceconstraint> distances = femData.Distances();
    std::vector<volumeconstraint> volumes = femData.Volumes();

    const int bodyIndex = physics->GetBodyCount();

    /*
        Capture all global offsets before appending the new body's data.
    */
    const int particleStart =
        bufferManager->NumElements(std::string(POSITION_BUFFER));

    const int distanceStart =
        bufferManager->NumElements(std::string(DISTANCE_BUFFER));

    const int particleCount = static_cast<int>(initialPositions.size());
    const int distanceCount = static_cast<int>(distances.size());

    const int particleEnd = particleStart + particleCount;
    const int distanceEnd = distanceStart + distanceCount;

    for (particleinfo& info : infos)
    {
        info.SetDynamic(true);

        // Important when more than one body is uploaded.
        info.SetBodyIndex(bodyIndex);
    }

    /*
        Convert body-local particle indices to global SSBO indices.

        Use particleStart, not the position count after appending.
    */
    GlobalDistanceConstraints(distances, particleStart);

    std::vector<float3> velocities(
        initialPositions.size(),
        float3::Zero
    );

    /*
        The delta buffer must contain exactly one float4 per particle.
        Its bytes are initialized as four actual floating-point zeros.
    */
    std::vector<float4> deltas(
        initialPositions.size(),
        float4{0.0f, 0.0f, 0.0f, 0.0f}
    );

    bufferManager->AppendData(
        std::string(POSITION_BUFFER),
        initialPositions
    );

    bufferManager->AppendData(
        std::string(FORCE_BUFFER),
        initialForces
    );

    bufferManager->AppendData(
        std::string(VELOCITY_BUFFER),
        velocities
    );

    bufferManager->AppendData(
        std::string(INFO_BUFFER),
        infos
    );

    bufferManager->AppendData(
        std::string(FLOAT4_DELTA_BUFFER),
        deltas
    );

    bufferManager->AppendData(
        std::string(DISTANCE_BUFFER),
        distances
    );

    bodyid result;

    result.particleRange = int2(
        particleStart,
        particleEnd
    );

    result.distanceRange = int2(
        distanceStart,
        distanceEnd
    );

    result.volumeRange = int2(0, 0);
    result.bodyNumber = bodyIndex;

    physics->GetManagedBodies().push_back(result);

    return result;
}

void GlobalDistanceConstraints(
    std::vector<distanceconstraint>& constraints,
    int particleStart)
{
    for (distanceconstraint& constraint : constraints)
    {
        constraint.indexA += particleStart;
        constraint.indexB += particleStart;
    }
}


}