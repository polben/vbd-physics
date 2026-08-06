/*

#pragma once

#include <map>
#include <vector>
#include "mesh_widget.h"
#include "scalars_math.h"

class Physics;

class VertexBind
{
public:
    VertexBind(int particleIndex, const float3& offset)
        : particleIndex(particleIndex), offset(offset)
    {
    }

    int particleIndex;
    float3 offset;
};

class MeshBinding
{
public:
    MeshWidget* mesh;
    std::vector<VertexBind> bindings;
    bodyid bodyId;
};

class FemBinder{

public:
    FemBinder(Physics* physics);

    bool AddMesh(bodyid& bodyId, MeshWidget* meshWidget);

    void DrawMeshes(GraphicsData* graphics);
    void WriteMeshesToStage(pxr::UsdStageRefPtr& stage, int frameNumber);

    std::vector<MeshBinding>& GetMeshBindings(){
        return meshes;
    }
private:

    

    Physics* physics;

    std::vector<MeshBinding> meshes;

};

*/