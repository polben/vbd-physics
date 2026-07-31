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

class FemBinder{

public:
    FemBinder(Physics* physics);

    bool AddMesh(bodyid& bodyId, MeshWidget* meshWidget);

    void DrawMeshes(GraphicsData* graphics);

private:

    struct MeshBinding
    {
        MeshWidget* mesh;
        std::vector<VertexBind> bindings;
    };

    Physics* physics;

    std::vector<MeshBinding> meshes;

};

