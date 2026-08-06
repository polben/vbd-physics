#pragma once

#include "poly_mesh.h"
#include "simulation_container.h"

#include "scalars_math.h"
#include "transform.h"
#include <vector>

class TetrahedralVertexBind
{
public:
    bool degenerate;

    int tetrahedronIndices[4];
    float baricentricWeights[4];

    int closestPositionDegenerate;
    float3 degenerateOffset;
};

class MeshBinding{
public:
    bodyid boundSimulationBody;
    std::vector<TetrahedralVertexBind> vertexBindings;
    const PolyMesh* polyMesh = nullptr;

};


class MeshBinder{

public:
    MeshBinder(SimulationContainer* simContainer);

    void CreateBinding(const bodyid& bodyid, const PolyMesh* polyMesh, const Transform* meshTransform);

    void Deform(const bodyid& bodyid, const std::vector<float3>& worldPositions, GraphicsData* graphics);

private:
    std::vector<MeshBinding> meshBindings;
    SimulationContainer* simContainer;
};