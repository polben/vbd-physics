#include "usd_reader.h"

#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usd/primRange.h>

#include <pxr/usd/usdGeom/mesh.h>

using namespace pxr;


bool USDReader::load(const std::string& filename)
{
    m_meshes.clear();

    UsdStageRefPtr stage = UsdStage::Open(filename);

    if (!stage)
    {
        return false;
    }


    for (UsdPrim prim : stage->Traverse())
    {
        if (!prim.IsA<UsdGeomMesh>())
            continue;


        UsdGeomMesh mesh(prim);


        USDMesh output;


        //
        // Vertices
        //
        VtArray<GfVec3f> points;

        if (mesh.GetPointsAttr().Get(&points))
        {
            output.vertices.reserve(points.size() * 3);

            for (const GfVec3f& p : points)
            {
                output.vertices.push_back(p[0]);
                output.vertices.push_back(p[1]);
                output.vertices.push_back(p[2]);
            }
        }


        //
        // Faces
        //
        VtArray<int> faceIndices;
        VtArray<int> faceCounts;


        mesh.GetFaceVertexIndicesAttr().Get(&faceIndices);
        mesh.GetFaceVertexCountsAttr().Get(&faceCounts);


        size_t index = 0;

        for (int count : faceCounts)
        {
            // USD supports arbitrary polygons.
            // Your renderer/physics wants triangles,
            // so triangulate fan-style.

            if (count < 3)
            {
                index += count;
                continue;
            }


            int first = faceIndices[index];

            for (int i = 1; i < count - 1; i++)
            {
                output.triangles.push_back(first);
                output.triangles.push_back(faceIndices[index + i]);
                output.triangles.push_back(faceIndices[index + i + 1]);
            }

            index += count;
        }


        m_meshes.push_back(std::move(output));
    }


    return true;
}