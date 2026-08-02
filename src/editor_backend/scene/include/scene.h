#pragma once


#include "poly_mesh.h"
#include <string>
#include <vector>

#include <pxr/usd/usdGeom/mesh.h>

class Scene{

public:
    Scene();

    ~Scene();

    void Open(std::string& filename);

    const std::vector<PolyMesh>& Meshes() const{
        return polyMeshes;
    }
    
    pxr::UsdStageRefPtr GetStagePointer() const;

    void Close();

protected:

private:


private:
    std::vector<PolyMesh> polyMeshes;
    std::string fileName;
    pxr::UsdStageRefPtr stagePtr;
};