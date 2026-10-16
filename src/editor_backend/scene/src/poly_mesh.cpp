#include "poly_mesh.h"
#include <pxr/usd/usdGeom/xformCache.h>
#include <vector>

#include <iostream>


PolyMesh::PolyMesh(pxr::UsdGeomMesh& usdMesh) : 
    pathInScene(usdMesh.GetPath()),
    meshPoints(readPoints(usdMesh)),
    faceCounts(readFaceCounts(usdMesh)),
    faceIndices(readFaceIndices(usdMesh))
{
    pxr::UsdGeomXformCache cache;

    localToWorld = cache.GetLocalToWorldTransform(usdMesh.GetPrim());
    worldToLocal = localToWorld.GetInverse();

    pxr::GfQuatd q = localToWorld.ExtractRotationQuat();

    initRotation = quaternion(
        (float)q.GetImaginary()[0],
        (float)q.GetImaginary()[1],
        (float)q.GetImaginary()[2],
        (float)q.GetReal());

    pxr::GfVec3d t = localToWorld.ExtractTranslation();

    initPosition = float3(
        (float)t[0],
        (float)t[1],
        (float)t[2]);

    BuildTriangleIndices();
}

// todo: important: use normals from input mesh, rework rendering
void PolyMesh::BuildTriangleIndices()
{
    triangleFans.clear();

    if (meshPoints.empty())
        return;

    // Calculate the mesh center of mass.
    float3 center(0.0f);

    for (const auto& p : meshPoints)
    {
        center += p;
    }

    center /= static_cast<float>(meshPoints.size());

    int faceIndexPrefixSum = 0;

    for (int faceCount : faceCounts)
    {
        if (faceCount < 3)
        {
            faceIndexPrefixSum += faceCount;
            continue;
        }

        const int first = faceIndices[faceIndexPrefixSum];

        // Triangulate the polygon using a triangle fan.
        for (int i = 1; i < faceCount - 1; ++i)
        {
            int a = first;
            int b = faceIndices[faceIndexPrefixSum + i];
            int c = faceIndices[faceIndexPrefixSum + i + 1];

            // Validate vertex indices.
            if (a < 0 || a >= meshPoints.size() ||
                b < 0 || b >= meshPoints.size() ||
                c < 0 || c >= meshPoints.size())
            {
                std::cerr << "PolyMesh::BuildTriangleIndices: "
                          << "invalid vertex index" << std::endl;
                continue;
            }

            const float3& va = meshPoints[a];
            const float3& vb = meshPoints[b];
            const float3& vc = meshPoints[c];

            // Calculate the triangle normal.
            float3 normal = float3::cross(vb - va, vc - va);

            // Calculate the triangle centroid.
            float3 triangleCenter = (va + vb + vc) / 3.0f;

            // Direction from the mesh center toward the triangle.
            float3 outward = triangleCenter - center;

            // Reverse the winding if the normal points inward.
            if (float3::dot(normal, outward) < 0.0f)
            {
                std::swap(b, c);
            }

            triangleFans.push_back(a);
            triangleFans.push_back(b);
            triangleFans.push_back(c);
        }

        faceIndexPrefixSum += faceCount;
    }
}


void PolyMesh::WriteAnimationFrame(pxr::UsdStageRefPtr stage, int frame, const std::vector<float3>& newPositions) const{

    if (newPositions.size() != meshPoints.size())
    {
        std::cerr << "PolyMesh::WriteAnimationFrame: expected "
                  << meshPoints.size()
                  << " vertices, got "
                  << newPositions.size()
                  << std::endl;
        return;
    }

    pxr::UsdPrim prim = stage->GetPrimAtPath(pathInScene);

    if (!prim)
        return;

    pxr::UsdGeomMesh mesh(prim);

    pxr::VtArray<pxr::GfVec3f> points;
    points.reserve(newPositions.size());

    for (const auto& p : newPositions)
    {
        points.emplace_back(p.x, p.y, p.z);
    }

    mesh.GetPointsAttr().Set(points, pxr::UsdTimeCode(frame));

    std::cout
            << "Writing "
            << newPositions.size()
            << " verts to "
            << pathInScene
            << " frame "
            << frame
            << std::endl;
}

std::vector<float3> PolyMesh::readPoints(const pxr::UsdGeomMesh& mesh)
    {
        pxr::VtArray<pxr::GfVec3f> usdPoints;
        mesh.GetPointsAttr().Get(&usdPoints);

        std::vector<float3> points;
        points.reserve(usdPoints.size());

        for (const auto& p : usdPoints)
            points.emplace_back(p[0], p[1], p[2]);

        return points;
    }

std::vector<int> PolyMesh::readFaceIndices(const pxr::UsdGeomMesh& mesh)
{
    pxr::VtArray<int> indices;
    mesh.GetFaceVertexIndicesAttr().Get(&indices);

    return {indices.begin(), indices.end()};
}

std::vector<int> PolyMesh::readFaceCounts(const pxr::UsdGeomMesh& mesh)
{
    pxr::VtArray<int> counts;
    mesh.GetFaceVertexCountsAttr().Get(&counts);

    return {counts.begin(), counts.end()};
}