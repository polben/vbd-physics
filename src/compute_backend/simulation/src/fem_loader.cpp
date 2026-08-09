#include "fem_loader.h"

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

    MeshBinder* meshBinder = simContainer->GetMeshBinder();


    std::vector<float3> initialPositions = femData->Positions();
    std::vector<float3> initialVelocities(initialPositions.size());
    std::vector<particleinfo> infos = femData->Infos();
    std::vector<distanceconstraint> edges = femData->Distances();

    const int bodyIndex = simContainer->GetLoadedBodies().size();


    const int particleStart = simContainer->GetPositions().size();

    const int distanceStart = simContainer->GetEdges().size();

    const int particleCount = static_cast<int>(initialPositions.size());
    const int distanceCount = static_cast<int>(edges.size());

    const int particleEnd = particleStart + particleCount;
    const int distanceEnd = distanceStart + distanceCount;

    for (particleinfo& info : infos)
    {
        info.SetDynamic(true);
        info.SetBodyIndex(bodyIndex);
        info.SetMass(1);
    }

    GlobalizeEdgeIndices(edges, particleStart);

    simContainer->AppendPositions(initialPositions);
    simContainer->AppendVelocities(initialVelocities);
    simContainer->AppendEdges(edges);
    simContainer->AppendInfos(infos);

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


