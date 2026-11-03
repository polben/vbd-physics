#include "fem_loader.h"

#include "double_math.h"
#include "poly_mesh.h"
#include "scalars_math.h"
#include "simulation_settings.h"
#include "solver_base.h"
#include <cstdlib>
#include <iostream>
#include <vector>
#include "logging.h"
#include <unordered_set>
#include <cstdint>
#include <algorithm>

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
    std::vector<float3> initialVelocities(initialPositions.size(), float3(0));
    std::vector<particleinfo> infos = femData->Infos();
    std::vector<distanceconstraint> distances = femData->Distances();

    bool randomVelicty = true;
    if(randomVelicty){
        for(int i = 0; i < initialVelocities.size(); i++){
            initialVelocities[i] = 
                float3(0, -1,0) ; 
                //randomVelocity(0.10);
                //float3(0);
        }
    }

    bool unevenVelocity = false;
    if(unevenVelocity){
        for(int i = 0; i < std::min((int)initialVelocities.size(), 20); i++){
            initialVelocities[i] += float3(0, -10, 0);
        }
    }

    bool centralVelocity = false;
    if(centralVelocity){
        float3 com = float3::Zero;
        for(int i = 0; i < initialPositions.size(); i++){
            com += initialPositions[i];
        }

        com /= (double)initialPositions.size();

        for(int i = 0; i < initialVelocities.size(); i++){
            float3 inVel = com - initialPositions[i];
            float3 normalInvel = float3::normalize(inVel);

            initialVelocities[i] += normalInvel * 0.5;
        }
    }


    int bodyId = solver->GetLoadedBodies().size();

    for (particleinfo& info : infos)
    {
        info.SetDynamic(true);
        info.SetBodyIndex(bodyId);
        info.SetMass(1);
    }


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


    // EDGES
    std::vector<edge> edges;
    edges.reserve(distances.size());
    for(const distanceconstraint& dc : distances){
        edges.push_back(edge(dc.indexA, dc.indexB));
    }

    std::vector<tetrahedron> tetrahedrons =
        ReconstructTetrahedrons(
            distances,
            initialPositions,
            0
        );


    bodyid bid = solver->AddBody(
        initialPositions, 
        initialVelocities, 
        distances, 
        tetrahedrons, 
        triangles,
        edges, 
        infos);


    if(outLoadedBody){
        *outLoadedBody = bid;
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

static double signed_tetrahedron_volume(
    float3 v0,
    float3 v1,
    float3 v2,
    float3 v3)
{
    float3 e1 = v1 - v0;
    float3 e2 = v2 - v0;
    float3 e3 = v3 - v0;

    return static_cast<double>(float3::dot(e1, float3::cross(e2, e3))) / 6.0;
}


std::vector<tetrahedron> FemLoader::ReconstructTetrahedrons(
    const std::vector<distanceconstraint>& distances,
    const std::vector<float3>& initialPositions,
    int particleStart)
{

    std::vector<tetrahedron> tetrahedrons;

    const int particleCount =
        static_cast<int>(initialPositions.size());

    if (particleCount < 4)
    {
        return tetrahedrons;
    }

    // Encode an undirected edge as a unique 64-bit key.
    auto EdgeKey = [](int a, int b) -> uint64_t
    {
        if (a > b)
        {
            std::swap(a, b);
        }

        return (static_cast<uint64_t>(
                    static_cast<uint32_t>(a)) << 32)
             | static_cast<uint32_t>(b);
    };

    std::unordered_set<uint64_t> edgeSet;
    edgeSet.reserve(distances.size() * 2);

    // The distance constraint indices are already globalized.
    for (const distanceconstraint& dc : distances)
    {
        edgeSet.insert(EdgeKey(dc.indexA, dc.indexB));
    }

    auto HasEdge = [&](int a, int b) -> bool
    {
        return edgeSet.find(EdgeKey(a, b)) != edgeSet.end();
    };

    const int particleEnd = particleStart + particleCount;

    int ignoredSmall = 0;

    // Enumerate candidate tetrahedra.
    for (int a = particleStart; a < particleEnd; ++a)
    {
        for (int b = a + 1; b < particleEnd; ++b)
        {
            if (!HasEdge(a, b))
            {
                continue;
            }

            for (int c = b + 1; c < particleEnd; ++c)
            {
                if (!HasEdge(a, c) ||
                    !HasEdge(b, c))
                {
                    continue;
                }

                for (int d = c + 1; d < particleEnd; ++d)
                {
                    if (!HasEdge(a, d) ||
                        !HasEdge(b, d) ||
                        !HasEdge(c, d))
                    {
                        continue;
                    }

                    // Convert global indices to local position indices.
                    const float3& p0 =
                        initialPositions[a - particleStart];

                    const float3& p1 =
                        initialPositions[b - particleStart];

                    const float3& p2 =
                        initialPositions[c - particleStart];

                    const float3& p3 =
                        initialPositions[d - particleStart];

                    // Calculate the signed rest volume.
                    double restVolume =
                        signed_tetrahedron_volume(p0, p1, p2, p3);

                    // Reject degenerate tetrahedra.
                    if (!std::isfinite(restVolume) ||
                        std::abs(restVolume) <= SimulationSettings::volumebarrierepsilon)
                    {
                        ignoredSmall++;
                        continue;
                    }

                    // Copy the indices so the loop variables remain untouched.
                    int t0 = a;
                    int t1 = b;
                    int t2 = c;
                    int t3 = d;

                    // Ensure positive orientation.
                    if (restVolume < 0.0)
                    {
                        std::swap(t2, t3);
                        restVolume = -restVolume;
                    }

                    // Store the tetrahedron with global indices and positive volume.
                    tetrahedrons.push_back({
                        t0,
                        t1,
                        t2,
                        t3,
                        restVolume
                    });

                }
            }
        }
    }

    if(ignoredSmall > 0){
        LOG_WARN() << "Ignored " << ignoredSmall << " tetrahedrons (volume < " << SimulationSettings::volumebarrierepsilon << ")";
    }


    return tetrahedrons;
}


