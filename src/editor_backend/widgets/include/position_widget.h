#pragma once



#include "base_interaction.h"
#include "base_widget.h"
#include "position_interaction.h"
#include "transform.h"
#include <memory>


class PositionWidget : public BaseWidget{

public:
    PositionWidget(Transform* parentTransform, float3 axisDirection);

    FemData GetPhysicsData() override;
    std::vector<obb> GetOBBs() override;

    float3 GetAxisDirection(){
        return axisDirection;
    }
    
protected:
    GraphicsData onGetRenderData(UserInput* input) override;
    std::unique_ptr<BaseInteraction> createInteraction() override;


private:
    float arrowLength = 0.2;
    float arrowWidth = 0.3;


private:
    float3 axisDirection;
    std::unique_ptr<PositionInteraction> positionInteraction;
};