#pragma once

#include "compute_buffer_manager.h"
#include "fem_data.h"
#include "scalars_math.h"
#include <string_view>
#include <vector>

class Physics;

namespace FemUploader{


    static constexpr std::string_view POSITION_BUFFER = "positions";
    static constexpr std::string_view VELOCITY_BUFFER = "velocities";
    static constexpr std::string_view FORCE_BUFFER = "forces";
    static constexpr std::string_view INFO_BUFFER    = "particleInfos";
    static constexpr std::string_view DISTANCE_BUFFER    = "distanceConstraints";
    static constexpr std::string_view FLOAT4_DELTA_BUFFER    = "float4DeltaBuffer";

    [[nodiscard]]
    bodyid Upload(FemData& femData, Physics* physics, ComputeBufferManager* bufferManager);

    void GlobalDistanceConstraints(std::vector<distanceconstraint>& distanceConstraints, int numParticles);

}