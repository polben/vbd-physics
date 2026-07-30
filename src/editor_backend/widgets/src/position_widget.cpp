#include "position_widget.h"
#include "base_widget.h"
#include "color_utils.h"
#include "fem_data.h"
#include "graphics_data.h"
#include "position_interaction.h"
#include "scalars_math.h"
#include "transform.h"
#include <memory>


PositionWidget::PositionWidget(Transform* parentTransform, float3 axisDirection) : BaseWidget(parentTransform, 0){
    this->axisDirection = axisDirection;

    this->positionInteraction = std::make_unique<PositionInteraction>(this);
    
}

FemData PositionWidget::GetPhysicsData(){
    return FemData();
}

GraphicsData PositionWidget::onGetRenderData(UserInput* input) {
    GraphicsData g;

    float3 position = getParent()->getPosition();
    float3 color;

    if(float3::ApproxEquals(axisDirection, float3::X)){
        color = Colors::Red;
    }

    if(float3::ApproxEquals(axisDirection, float3::Y)){
        color = Colors::Green;
    }

    if(float3::ApproxEquals(axisDirection, float3::Z)){
        color = Colors::Blue;
    }

    g.Add(Graphics::Cone(axisDirection, position + axisDirection, color, arrowLength, arrowWidth));

    return g;
}

std::vector<obb> PositionWidget::GetOBBs()
{
    float3 parentPosition = getParent()->getPosition();

    float3 center = parentPosition + axisDirection * (arrowLength * 0.5f);

    float3 size(
        axisDirection.x ? arrowLength : arrowWidth * 2.0f,
        axisDirection.y ? arrowLength : arrowWidth * 2.0f,
        axisDirection.z ? arrowLength : arrowWidth * 2.0f
    );

    



    return { obb(center + axisDirection, size) };
}

std::unique_ptr<BaseInteraction> PositionWidget::createInteraction() {
    return std::make_unique<PositionInteraction>(this);
};

