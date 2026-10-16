#include "fem_loader.h"

#include "poly_mesh.h"
#include "scalars_math.h"
#include "solver_base.h"
#include <cstdlib>
#include <iostream>
#include <vector>
#include "logging.h"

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
bool FemLoader::TransferToSimulation(const FemData* femData, bodyid* outLoadedBody, const PolyMesh& polyMesh){

    if(femData == nullptr){
        std::cerr << "Cannot transfer fem data, nullpointer" << std::endl;

        if(outLoadedBody){
            *outLoadedBody = bodyid::nullbody;
        }
        
        return false;
    }

    if(femData->Positions().size() <= 0){
        LOG_ERROR() << "Fem data contains no positions";
        return false;
    }


    std::vector<float3> initialPositions = femData->Positions();
    std::vector<float3> initialVelocities(initialPositions.size());
    std::vector<particleinfo> infos = femData->Infos();
    std::vector<distanceconstraint> distances = femData->Distances();

    for(int i = 0; i < initialVelocities.size(); i++){
        initialVelocities[i] = 
            //float3(0, -99,0) ; 
            //randomVelocity(1000.0);
            float3(0);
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

    /*if(bodyIndex == 1){
        for(int i = 0; i < infos.size(); i++){
            infos[i].SetDynamic(false);
        }
    }*/

    GlobalizeEdgeIndices(distances, particleStart);

    bool error = false;
    for(const distanceconstraint& dc : distances){
        if(dc.indexA < 0 || dc.indexA >= particleEnd || dc.indexB < 0 || dc.indexB >= particleEnd){
            std::cerr << "distance constraint indexing is invalid!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
            error = true;
        }
    }

    if(error){
        std::cerr << "distance constraint indexing is invalid!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
        return false;
    }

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


    // TRIANGLES
    std::vector<triangle> triangles;
    triangles.reserve(polyMesh.GetTriangleFans().size());

    const std::vector<int>& triangleIndices = polyMesh.GetTriangleFans();
    for(int i = 0; i < triangleIndices.size(); i+=3){
        int a = triangleIndices[i + 0];
        int b = triangleIndices[i + 1];
        int c = triangleIndices[i + 2];

        if(a < 0 || a >= initialPositions.size()){
            std::cerr << "invalid triangle index" << std::endl;
            continue;
        }

        if(b < 0 || b >= initialPositions.size()){
            std::cerr << "invalid triangle index" << std::endl;
            continue;
        }

        if(c < 0 || c >= initialPositions.size()){
            std::cerr << "invalid triangle index" << std::endl;
            continue;
        }

        triangles.push_back(triangle(a,b,c));
    }

    GlobalizeTriangleIndices(triangles, particleStart);

    // EDGES
    std::vector<edge> edges;
    edges.reserve(distances.size());
    for(const distanceconstraint& dc : distances){
        edges.push_back(edge(dc.indexA, dc.indexB));
    }

    error = false;
    for(const edge& e : edges){
        if(e.a < 0 || e.a >= particleEnd || e.b < 0 || e.b >= particleEnd){
            std::cerr << "edge indexing is invalid!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
            error = true;
        }
    }

    if(error){
        std::cerr << "edge indexing is invalid!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
        return false;
    }

    // dummy variables
    std::vector<int> tetrahedrons;

    solver->AddBody(result, initialPositions, initialVelocities, distances, tetrahedrons, triangles, edges, infos);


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

void FemLoader::GlobalizeTriangleIndices(
    std::vector<triangle>& triangles,
    int particleStart)
{
    for (triangle& constraint : triangles)
    {
        constraint.a += particleStart;
        constraint.b += particleStart;
        constraint.c += particleStart;
    }
}


