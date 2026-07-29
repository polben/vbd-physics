#pragma once


#include "base_widget.h"
#include "graphics_data.h"

class RotationWidget : public BaseWidget{
public:
    RotationWidget(Transform* parentTransform);

    FemData GetPhysicsData() override;
    std::vector<obb> GetOBBs() override;

    float GetRadius(){
        return radius;
    }
    
protected:
    GraphicsData onGetRenderData(UserInput* input) override;
    std::unique_ptr<BaseInteraction> createInteraction() override;


private:
    std::vector<float3> spherePointFibonacci(float radius, float spacing);

private:
    float radius = 1;
};