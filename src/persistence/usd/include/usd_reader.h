#pragma once

#include <string>
#include <vector>

struct USDMesh
{
    std::vector<float> vertices;   // xyzxyzxyz...
    std::vector<unsigned int> triangles; // indices in groups of 3
};

class USDReader
{
public:
    bool load(const std::string& filename);

    const std::vector<USDMesh>& meshes() const
    {
        return m_meshes;
    }

private:
    std::vector<USDMesh> m_meshes;
};