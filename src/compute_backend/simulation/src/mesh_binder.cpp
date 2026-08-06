#include "mesh_binder.h"
#include "graphics_data.h"
#include "poly_mesh.h"
#include "transform.h"
#include <vector>

#include "transform.h"

namespace
{
    constexpr float TET_EPSILON = 1e-8f;

    inline float DistanceSquared(const float3& a, const float3& b)
    {
        float3 d = a - b;
        return float3::dot(d, d);
    }

    inline float SignedTetVolume(
        const float3& a,
        const float3& b,
        const float3& c,
        const float3& d)
    {
        return float3::dot(
            b - a,
            float3::cross(c - a, d - a));
    }

    bool ComputeBarycentric(
        const float3& p,
        const float3& a,
        const float3& b,
        const float3& c,
        const float3& d,
        float w[4])
    {
        float det = SignedTetVolume(a, b, c, d);

        if (std::fabs(det) < TET_EPSILON)
            return false;

        float invDet = 1.0f / det;

        w[0] = SignedTetVolume(p, b, c, d) * invDet;
        w[1] = SignedTetVolume(a, p, c, d) * invDet;
        w[2] = SignedTetVolume(a, b, p, d) * invDet;
        w[3] = SignedTetVolume(a, b, c, p) * invDet;

        return true;
    }
}

MeshBinder::MeshBinder(SimulationContainer* simContainer){
    this->simContainer = simContainer;
}

void MeshBinder::Deform(
    const bodyid& bodyid,
    const std::vector<float3>& worldPositions,
    GraphicsData* graphics)
{
    //----------------------------------------------------
    // Find binding
    //----------------------------------------------------

    const MeshBinding* meshBinding = nullptr;

    for (const MeshBinding& binding : meshBindings)
    {
        if (binding.boundSimulationBody.bodyNumber == bodyid.bodyNumber)
        {
            meshBinding = &binding;
            break;
        }
    }

    if (meshBinding == nullptr)
    {
        std::cerr << "MeshBinder::Deform(): no binding found.\n";
        return;
    }

    //----------------------------------------------------
    // Validate particle range
    //----------------------------------------------------

    if (bodyid.particleRange.y > static_cast<int>(worldPositions.size()))
    {
        std::cerr << "MeshBinder::Deform(): particle range exceeds supplied positions.\n";
        return;
    }

    const std::vector<int>& tris = meshBinding->polyMesh->GetTriangleFans();
    const std::vector<TetrahedralVertexBind>& binds = meshBinding->vertexBindings;

    //----------------------------------------------------
    // Reconstruct every vertex
    //----------------------------------------------------

    std::vector<float3> deformedVertices;
    deformedVertices.reserve(binds.size());

    for (const TetrahedralVertexBind& bind : binds)
    {
        if (bind.degenerate)
        {
            deformedVertices.push_back(
                worldPositions[bind.closestPositionDegenerate] +
                bind.degenerateOffset);
        }
        else
        {
            float3 p = float3::Zero;

            for (int i = 0; i < 4; ++i)
            {
                p += worldPositions[bind.tetrahedronIndices[i]] *
                     bind.baricentricWeights[i];
            }

            deformedVertices.push_back(p);
        }
    }

    //----------------------------------------------------
    // Draw triangles
    //----------------------------------------------------

    for (size_t i = 0; i < tris.size(); i += 3)
    {
        graphics->addTriange(
            deformedVertices[tris[i + 0]],
            deformedVertices[tris[i + 1]],
            deformedVertices[tris[i + 2]],
            Colors::RGB);
    }
}

void MeshBinder::CreateBinding(
    const bodyid& bodyid,
    const PolyMesh* polyMesh,
    const Transform* meshTransform)
{
    const std::vector<float3>& positions = simContainer->GetPositions();
    const std::vector<float3>& meshVertices = polyMesh->Vertices();

    MeshBinding binding;
    binding.boundSimulationBody = bodyid;
    binding.vertexBindings.reserve(meshVertices.size());

    const int particleStart = bodyid.particleRange.x;
    const int particleEnd   = bodyid.particleRange.y;

    for (const float3& localVertex : meshVertices)
    {
        const float3 meshWorld = meshTransform->TransformPoint(localVertex);

        //----------------------------------------------------
        // Find four closest particles without sorting.
        //----------------------------------------------------

        float bestDist[4] =
        {
            FLT_MAX,
            FLT_MAX,
            FLT_MAX,
            FLT_MAX
        };

        int bestIndex[4] =
        {
            -1,-1,-1,-1
        };

        for (int p = particleStart; p < particleEnd; ++p)
        {
            float d2 = DistanceSquared(meshWorld, positions[p]);

            for (int k = 0; k < 4; ++k)
            {
                if (d2 < bestDist[k])
                {
                    for (int j = 3; j > k; --j)
                    {
                        bestDist[j] = bestDist[j - 1];
                        bestIndex[j] = bestIndex[j - 1];
                    }

                    bestDist[k] = d2;
                    bestIndex[k] = p;
                    break;
                }
            }
        }

        TetrahedralVertexBind bind{};

        //----------------------------------------------------
        // Degenerate?
        //----------------------------------------------------

        bool degenerate = false;

        for (int i = 0; i < 4; ++i)
        {
            if (bestIndex[i] < 0)
                degenerate = true;
        }

        if (!degenerate)
        {
            float volume =
                SignedTetVolume(
                    positions[bestIndex[0]],
                    positions[bestIndex[1]],
                    positions[bestIndex[2]],
                    positions[bestIndex[3]]);

            degenerate = std::fabs(volume) < TET_EPSILON;
        }

        bind.degenerate = degenerate;

        if (degenerate)
        {
            bind.closestPositionDegenerate = bestIndex[0];
            bind.degenerateOffset =
                meshWorld - positions[bestIndex[0]];
        }
        else
        {
            for (int i = 0; i < 4; ++i)
                bind.tetrahedronIndices[i] = bestIndex[i];

            ComputeBarycentric(
                meshWorld,
                positions[bestIndex[0]],
                positions[bestIndex[1]],
                positions[bestIndex[2]],
                positions[bestIndex[3]],
                bind.baricentricWeights);
        }

        binding.vertexBindings.push_back(bind);
    }

    binding.polyMesh = polyMesh;

    meshBindings.push_back(std::move(binding));
}
