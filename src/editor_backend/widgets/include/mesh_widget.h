#pragma once


#include "base_widget.h"
#include "poly_mesh.h"
#include <vector>


class MeshWidget : public BaseWidget{

public:
    MeshWidget(Transform* parentTransform, const PolyMesh& polyMesh);

    const std::vector<float3>& GetVertices(){
        return polyMesh.Vertices();
    }
    const std::vector<int>& GetTriangleFans() const{
        return polyMesh.GetTriangleFans();
    };

    const PolyMesh& GetPolyMesh(){
        return polyMesh;
    }

    FemData GetPhysicsData() override;
    std::vector<obb> GetOBBs() override;

protected:
    GraphicsData onGetRenderData(UserInput* input) override;
    std::unique_ptr<BaseInteraction> createInteraction() override;


private:
    const PolyMesh&  polyMesh;
};