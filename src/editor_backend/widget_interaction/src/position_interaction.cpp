#include "position_interaction.h"
#include "base_interaction.h"
#include "base_widget.h"

#include "graphics_data.h"
#include "position_widget.h"
#include "transform.h"


PositionInteraction::PositionInteraction(BaseWidget* owningWidget) : BaseInteraction(owningWidget){

}

void PositionInteraction::onInteract(UserInput* input) {

    PositionWidget* positionWidget = (PositionWidget*)this->GetWidget();
    if(positionWidget == nullptr){
        return;
    }

    Transform* widgetParent = positionWidget->getParent();

    float3 totalDrag;
    float3 deltaDrag;
    float3 initNormal;
    float3 initLocalNormal;

    float3 axisDir = positionWidget->GetAxisDirection();


    GetInteractionUtil().LinearDrag(
        input,
        positionWidget,
        &deltaDrag,
        &totalDrag,
        &initNormal,
        &initLocalNormal,
        &axisDir,
        nullptr
    );

    float3 oldPosition = widgetParent->getPosition();
    positionWidget->getParent()->setPosition(oldPosition + deltaDrag);

};
