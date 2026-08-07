#include "fem_loader.h"

#include "compute_buffer_manager.h"
#include "mesh_binder.h"
#include "scalars_math.h"
#include <iostream>
#include <vector>

FemLoader::FemLoader(SimulationContainer* simContainer){
    this->simContainer = simContainer;
}

bool FemLoader::TransferToSimulation(const FemData* femData, bodyid* outLoadedBody){

    if(femData == nullptr){
        std::cerr << "Cannot transfer fem data, nullpointer" << std::endl;

        if(outLoadedBody){
            *outLoadedBody = bodyid::nullbody;
        }
        
        return false;
    }

    ComputeBufferManager* bufferManager = simContainer->GetBufferManager();
    MeshBinder* meshBinder = simContainer->GetMeshBinder();


    std::vector<float3> initialPositions = femData->Positions();
    std::vector<float3> initialVelocities(initialPositions.size());
    std::vector<float3> initialGradients(initialPositions.size());
    std::vector<particleinfo> infos = femData->Infos();
    std::vector<distanceconstraint> edges = femData->Distances();

    const int bodyIndex = simContainer->GetLoadedBodies().size();


    const int particleStart =
        bufferManager->NumElements(std::string(simContainer->POSITION_BUFFER));

    const int distanceStart =
        bufferManager->NumElements(std::string(simContainer->DISTANCE_BUFFER));

    const int particleCount = static_cast<int>(initialPositions.size());
    const int distanceCount = static_cast<int>(edges.size());

    const int particleEnd = particleStart + particleCount;
    const int distanceEnd = distanceStart + distanceCount;

    for (particleinfo& info : infos)
    {
        info.SetDynamic(true);

        // Important when more than one body is uploaded.
        info.SetBodyIndex(bodyIndex);
    }

    GlobalizeEdgeIndices(edges, particleStart);

    bufferManager->AppendData(
        std::string(simContainer->POSITION_BUFFER),
        initialPositions
    );

    bufferManager->AppendData(
        std::string(simContainer->VELOCITY_BUFFER),
        initialVelocities
    );

    bufferManager->AppendData(
        std::string(simContainer->INFO_BUFFER),
        infos
    );

    bufferManager->AppendData(
        std::string(simContainer->DISTANCE_BUFFER),
        edges
    );

    bufferManager->AppendData(
        std::string(simContainer->GRADIENT_BUFFER),
        initialGradients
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

    simContainer->GetLoadedBodies().push_back(result);

    if(outLoadedBody){
        *outLoadedBody = result;
    }

    return true;
}


void FemLoader::GlobalizeEdgeIndices(
    std::vector<distanceconstraint>& constraints,
    int particleStart)
{
    for (distanceconstraint& constraint : constraints)
    {
        constraint.indexA += particleStart;
        constraint.indexB += particleStart;
    }
}


