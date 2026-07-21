#include "widget/widget_interaction/grid_interaction.h"
#include "color_utils.h"
#include "editor/ray_utils.h"
#include "graphics_data.h"
#include "widget/widget_interaction/base_interaction.h"

#include "widget/widgets/grid_widget.h"
#include "widget/widget_utils/widget_utils.h"

#include <vector>

GridInteraction::GridInteraction(GridWidget* widget) : BaseInteraction(){
    this->gridWidget = widget;
}

void GridInteraction::update(Input& input) {

    float3 intersectionPoint;
    float3 intersectionNormal;
    float3 localNormal;

    bool intersectsGrid = RayUtils::IntersectsOBBs(
        input.mouseRay, 
        gridWidget->onGetBoundingBoxes(), 
        &intersectionPoint,
        &intersectionNormal,
        &localNormal
    );

    if(input.leftMousePressed){
        initialGridSize = this->gridWidget->getGridData().getGridSize();
        initialDragNormal = intersectionNormal;
        initialLocalNormal = localNormal;
    }

    float3 dragDelta;

    float3 dragVector = directionalDrag.projectedLinearDrag(input, intersectionPoint, intersectionNormal, dragDelta, gridWidget);
    
    /*gridWidget->addDrawData(Graphics::Arrow(dragVector, float3::Zero, Colors::Red, float3::length(dragVector)));
    gridWidget->addDrawData(Graphics::Arrow(initialDragNormal, float3::Zero, Colors::Green));
    gridWidget->addDrawData(Graphics::Arrow(localNormal, float3::Zero, Colors::Blue));
    */
    
    // * 2 because size is halfed when centered
    float amountAlongNormal = float3::dot(dragVector * 2, initialDragNormal);

    float3 resizeAxis = float3::abs(initialLocalNormal);
    
    float3 newSize = initialGridSize + resizeAxis * amountAlongNormal;
    

    if(input.leftMouseDown){

        this->gridWidget->getGridData().setSize(newSize);
    }


};

