#include "grid_interaction.h"
#include "graphics_data.h"
#include "ray_utils.h"
#include "base_interaction.h"

#include "grid_widget.h"

GridInteraction::GridInteraction(GridWidget* widget) : BaseInteraction(widget){
    this->gridWidget = widget;
}

void GridInteraction::onInteract(UserInput* input) {

    GridWidget* gridWidget = (GridWidget*)this->GetWidget();
    if(gridWidget == nullptr){
        return;
    }

    float3 deltaDrag;
    float3 totalDrag;
    float3 initNormal;
    float3 initLocalNormal;

    GraphicsData debugData;
    GetInteractionUtil().LinearDrag(
        input,
        gridWidget,
        &deltaDrag,
        &totalDrag,
        &initNormal,
        &initLocalNormal,
        nullptr,
        &debugData
    );

    GetWidget()->addDrawData(debugData);

    // i guess this could be made easier to understand :D

    float3 localDelta = gridWidget->getParent()->InverseTransformDirection(deltaDrag);

    float dragAmount = float3::dot(localDelta, initLocalNormal) * 2.0f;

    float3 oldSize = gridWidget->getGridData().getGridSize();

    float3 sizeAxis = float3::abs(initLocalNormal);

    float3 newSize = oldSize + sizeAxis * dragAmount;

    gridWidget->getGridData().setSize(newSize);

};

