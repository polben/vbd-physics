#include "mesh_widget.h"
#include "base_widget.h"
#include "fem_data.h"
#include "graphics_data.h"


#include "transform.h"

MeshWidget::MeshWidget(Transform* parentTransform, USDMesh& meshData) : BaseWidget(parentTransform, 0){
    vertices.clear();
    triangles.clear();

    for(int i = 0; i < meshData.vertices.size(); i+=3){
        float x = meshData.vertices[i+0];
        float y = meshData.vertices[i+1];
        float z = meshData.vertices[i+2];
        vertices.push_back(float3(x,y,z));
    }

    for(int triangleIndex : meshData.triangles){
        triangles.push_back(triangleIndex);
    }
}

FemData MeshWidget::GetPhysicsData() {
    return FemData();
};

std::vector<obb> MeshWidget::GetOBBs() {
    return {};
};

GraphicsData MeshWidget::onGetRenderData(UserInput* input) {
    GraphicsData g;


    for(int i = 0; i < triangles.size(); i+=3){
        int indexV1 = triangles[i];
        int indexV2 = triangles[i + 1];
        int indexV3 = triangles[i + 2];

        float3 v1 = getParent()->TransformPoint(vertices[indexV1]);
        float3 v2 = getParent()->TransformPoint(vertices[indexV2]);
        float3 v3 = getParent()->TransformPoint(vertices[indexV3]);

        g.addTriange(v1, v2, v3);
    }

    return g;
};

std::unique_ptr<BaseInteraction> MeshWidget::createInteraction() {
    return nullptr;
};