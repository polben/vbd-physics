#include "mesh_widget.h"
#include "base_widget.h"
#include "color_utils.h"
#include "fem_data.h"
#include "graphics_data.h"


#include "poly_mesh.h"
#include "transform.h"
#include <vector>


MeshWidget::MeshWidget(Transform* parentTransform, const PolyMesh& polyMesh) : 
    BaseWidget(parentTransform, 0),
    polyMesh(polyMesh)
{
}



FemData MeshWidget::GetPhysicsData() {
    return FemData();
};

std::vector<obb> MeshWidget::GetOBBs() {
    return {};
};

GraphicsData MeshWidget::onGetRenderData(UserInput* input)
{
    GraphicsData g;

    const auto& tris = GetTriangleFans();
    const auto& vertices = GetVertices();

    for (size_t i = 0; i < tris.size(); i += 3)
    {
        float3 v0 = vertices[tris[i + 0]];
        float3 v1 = vertices[tris[i + 1]];
        float3 v2 = vertices[tris[i + 2]];

        v0 = getParent()->TransformPoint(v0);
        v1 = getParent()->TransformPoint(v1);
        v2 = getParent()->TransformPoint(v2);

        g.addTriange(v0, v1, v2, Colors::RGB);
    }

    return g;
}

std::unique_ptr<BaseInteraction> MeshWidget::createInteraction() {
    return nullptr;
};

std::vector<int>& GetTriangles(){

}