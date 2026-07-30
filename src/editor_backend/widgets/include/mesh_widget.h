#pragma once


#include "base_widget.h"
#include "usd_reader.h"
#include <vector>


class MeshWidget : public BaseWidget{

public:
    MeshWidget(Transform* parentTransform, USDMesh& meshData);


    FemData GetPhysicsData() override;
    std::vector<obb> GetOBBs() override;

    
protected:
    GraphicsData onGetRenderData(UserInput* input) override;
    std::unique_ptr<BaseInteraction> createInteraction() override;


private:
    std::vector<float3> vertices;
    std::vector<int> triangles;

};