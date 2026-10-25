#include "poly_mesh.h"
#include <filesystem>
#include <gmsh.h>


class MshReader{

public:
    MshReader();

    PolyMesh loadMesh(const std::string& meshName);


private:
    const std::filesystem::path meshDirPath = "/home/ben/IPC-main/input/tetMeshes/";
};