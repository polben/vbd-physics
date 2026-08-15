#include "fem_loader.h"

#include "scalars_math.h"
#include "solver_base.h"
#include <cstdlib>
#include <iostream>
#include <vector>

FemLoader::FemLoader(SolverBase* solver){
    this->solver = solver;
}

namespace{
    float3 randomVelocity(float scale)
    {
        float r1 = rand() / (float)RAND_MAX - 0.5f;
        float r2 = rand() / (float)RAND_MAX - 0.5f;
        float r3 = rand() / (float)RAND_MAX - 0.5f;

        return float3(r1, r2, r3) * scale * 2.0f;
    }

}
bool FemLoader::TransferToSimulation(const FemData* femData, bodyid* outLoadedBody){

    if(femData == nullptr){
        std::cerr << "Cannot transfer fem data, nullpointer" << std::endl;

        if(outLoadedBody){
            *outLoadedBody = bodyid::nullbody;
        }
        
        return false;
    }


    std::vector<float3> initialPositions = femData->Positions();
    std::vector<float3> initialVelocities(initialPositions.size());
    std::vector<particleinfo> infos = femData->Infos();
    std::vector<distanceconstraint> distances = femData->Distances();

    float randomVelocityScale = 10.0f; 
    for(int i = 0; i < initialVelocities.size(); i++){
        initialVelocities[i] = randomVelocity(randomVelocityScale);
    }

    const int bodyIndex = solver->GetLoadedBodies().size();


    const int particleStart = solver->NumVertices();

    const int distanceStart = solver->NumDistances();

    const int particleCount = static_cast<int>(initialPositions.size());
    const int distanceCount = static_cast<int>(distances.size());

    const int particleEnd = particleStart + particleCount;
    const int distanceEnd = distanceStart + distanceCount;

    for (particleinfo& info : infos)
    {
        info.SetDynamic(true);
        info.SetBodyIndex(bodyIndex);
        info.SetMass(1);
    }
    // infos[0].SetMass(1);

    GlobalizeEdgeIndices(distances, particleStart);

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

    // dummy variables
    std::vector<int> tetrahedrons;
    std::vector<int> triangleIndices;
    std::vector<int> edgeIndices;

    solver->AddBody(result, initialPositions, initialVelocities, distances, tetrahedrons, triangleIndices, edgeIndices, infos);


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


