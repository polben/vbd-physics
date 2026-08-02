#include "scene.h"
#include "poly_mesh.h"
#include <filesystem>
#include <pxr/usd/usd/common.h>
#include <string>

#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usd/primRange.h>

#include <pxr/usd/usdGeom/mesh.h>

#include <iostream>
#include <vector>

using namespace pxr;

Scene::Scene(){
    

}

Scene::~Scene(){
}

void Scene::Open(std::string& filename){
    this->fileName = filename;

    polyMeshes.clear();

    this->stagePtr = pxr::UsdStage::Open(filename);

    
    if (!GetStagePointer())
    {
        std::cerr << "Stage pointer not acquired" << std::endl;
        return;
    }

    



    for (UsdPrim prim : GetStagePointer()->Traverse())
    {
        if (!prim.IsA<UsdGeomMesh>()){
            continue;
        }

        UsdGeomMesh geomMesh(prim);
        PolyMesh polyMesh(geomMesh);
        polyMeshes.push_back(polyMesh);
    }

    //WriteTestAnimation(stage);
}

void Scene::Close(){
    std::filesystem::path output = std::filesystem::path(fileName).replace_filename("animated.usda");

    GetStagePointer()->GetRootLayer()->Export(output.string());
}


pxr::UsdStageRefPtr Scene::GetStagePointer() const{
    return this->stagePtr;
}
