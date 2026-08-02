#pragma once

#include "scalars_math.h"
#include <pxr/base/gf/matrix4d.h>
#include <pxr/usd/sdf/path.h>
#include <vector>

#include <pxr/usd/usdGeom/mesh.h>

class PolyMesh{

public:

    PolyMesh(pxr::UsdGeomMesh& usdMesh);

    void WriteAnimationFrame(pxr::UsdStageRefPtr stage, int frame, const std::vector<float3>& newPositions) const;

    const std::vector<float3>& Vertices() const {
        return meshPoints;
    }

    const std::vector<int>& FaceCounts() const {
        return faceCounts;
    }

    const std::vector<int>& FaceIndices() const {
        return faceIndices;
    }

    const std::vector<int>& GetTriangleFans() const{
        return triangleFans;
    }

    const pxr::SdfPath& GetPath() const{
        return pathInScene;
    }
    
    pxr::GfMatrix4d GetWorldToLocal() const {
        return worldToLocal;
    }

    pxr::GfMatrix4d GetLocalToWorld() const {
        return localToWorld;
    }
    
    quaternion GetInitRotation() const {
        return initRotation;
    }

    float3 GetInitPosition() const{
        return initPosition;
    }
    
private:
    std::vector<float3> readPoints(const pxr::UsdGeomMesh& mesh);
    std::vector<int> readFaceIndices(const pxr::UsdGeomMesh& mesh);
    std::vector<int> readFaceCounts(const pxr::UsdGeomMesh& mesh);

    void BuildTriangleIndices();


private:
    const pxr::SdfPath pathInScene;
    const std::vector<float3> meshPoints;
    const std::vector<int> faceIndices;
    const std::vector<int> faceCounts;
    std::vector<int> triangleFans;

    pxr::GfMatrix4d worldToLocal;
    pxr::GfMatrix4d localToWorld;
    float3 initPosition;
    quaternion initRotation;
};