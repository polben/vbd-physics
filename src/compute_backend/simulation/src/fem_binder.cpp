/*

#include "color_utils.h"
#include "graphics_data.h"
#include "physics.h"


#include "fem_binder.h"
#include "mesh_widget.h"
#include "scalars_math.h"
#include <pxr/usd/sdf/path.h>
#include <vector>

#include "transform.h"

FemBinder::FemBinder(Physics* physics) {
    this->physics = physics;
}

bool FemBinder::AddMesh(bodyid& bodyId, MeshWidget* meshWidget)
{
    
    std::vector<float3> positions = physics->getPositions();

    int particleStart = bodyId.particleRange.x;
    int particleEnd   = bodyId.particleRange.y;

    const std::vector<float3>& meshVertices = meshWidget->GetVertices();

    MeshBinding binding;
    binding.mesh = meshWidget;
    binding.bodyId = bodyId;
    binding.bindings.reserve(meshVertices.size());

    Transform* widgetTransform = meshWidget->getParent();

    for (const float3& vertex : meshVertices)
    {
        // Convert mesh vertex from local -> world
        float3 worldVertex = widgetTransform->TransformPoint(vertex);

        float bestDistance = 9999999.0;
        int bestParticle = particleStart;

        for (int p = particleStart; p < particleEnd; ++p)
        {
            float3 d = positions[p] - worldVertex;
            float dist = float3::dot(d, d);   // or lengthSquared()

            if (dist < bestDistance)
            {
                bestDistance = dist;
                bestParticle = p;
            }
        }

        float3 offset = worldVertex - positions[bestParticle];

        binding.bindings.emplace_back(bestParticle, offset);
    }

    meshes.push_back(std::move(binding));

    return true;
}

void FemBinder::DrawMeshes(GraphicsData* graphics)
{
    std::vector<float3> positions = physics->getPositions();

    for (const MeshBinding& binding : meshes)
    {
        const auto& binds = binding.bindings;
        const auto& tris = binding.mesh->GetTriangleFans();

        for (size_t i = 0; i < tris.size(); i += 3)
        {
            const VertexBind& b0 = binds[tris[i + 0]];
            const VertexBind& b1 = binds[tris[i + 1]];
            const VertexBind& b2 = binds[tris[i + 2]];

            float3 v0 = positions[b0.particleIndex] + b0.offset;
            float3 v1 = positions[b1.particleIndex] + b1.offset;
            float3 v2 = positions[b2.particleIndex] + b2.offset;

            graphics->addTriange(v0, v1, v2, Colors::RGB);
        }
    }
}


*/