#include "fem_uploader.h"

#include "activate_context.h"
#include "opengl_context.h"
#include "physics.h"

namespace FemUploader {


[[nodiscard]]
bodyid Upload(FemData* femData, Physics* physics, ComputeBufferManager* bufferManager){

    ActivateContext ctx((OpenglContext*)physics);

    if(femData == nullptr){
        std::cerr << "Cannot add data from nullptr" << std::endl;
        return bodyid::nullbody;
    }

    if(!femData->HasData()){
        std::cerr << "Passed data is empty" << std::endl;
        return bodyid::nullbody;
    }
    
    std::vector<float3> initialPositions = femData->Positions();
    std::vector<particleinfo> infos = femData->Infos();
    std::vector<distanceconstraint> distances = femData->Distances();
    std::vector<volumeconstraint> volumes = femData->Volumes();

    for(particleinfo& info : infos){
        info.SetDynamic(true);
    }

    std::vector<float3> velocities(initialPositions.size(), float3::Zero);

    bufferManager->AppendData(std::string(FemUploader::POSITION_BUFFER), initialPositions);
    bufferManager->AppendData(std::string(FemUploader::VELOCITY_BUFFER), velocities);
    bufferManager->AppendData(std::string(FemUploader::INFO_BUFFER), infos);


    GlobalDistanceConstraints(distances, 
        bufferManager->NumElements(std::string(POSITION_BUFFER)));

    bufferManager->AppendData(std::string(DISTANCE_BUFFER), distances);

    bodyid result;

    const int bodyIndex = physics->GetBodyCount();

    const int particleStart = bufferManager->NumElements(std::string(FemUploader::POSITION_BUFFER)) - initialPositions.size();
    const int particleCount = initialPositions.size();
    const int particleEnd   = particleStart + particleCount;

    result.particleRange = int2(particleStart, particleEnd);

    const int distanceStart = bufferManager->NumElements(std::string(FemUploader::DISTANCE_BUFFER)) - distances.size();
    const int distanceCount = distances.size();

    result.distanceRange = int2(distanceStart, distanceStart + distanceCount);
    result.volumeRange   = int2(0, 0);

    result.bodyNumber = bodyIndex;

    physics->GetManagedBodies().push_back(result);


    return result;
}

void GlobalDistanceConstraints(std::vector<distanceconstraint>& distanceConstraints, int numParticles){
    for(int i = 0; i < distanceConstraints.size(); i++){
        distanceConstraints[i].indexA += numParticles;
        distanceConstraints[i].indexB += numParticles;
    }
}


}