#include "widget_interaction/grid_interaction.h"
#include "graphics_data.h"
#include "widget_interaction/base_interaction.h"

#include "grid_widget.h"
#include "widget_selector.h"
#include "widget_utils.h"
#include <vector>

GridInteraction::GridInteraction(GridWidget* widget) : BaseInteraction(){
    this->gridWidget = widget;
}

void GridInteraction::update(Input& input) {


    

    float3 intersectionPoint;
    float3 intersectionNormal;
    bool intersectsGrid = WidgetUtils::IntersectsAABBs( input, gridWidget->onGetBoundingBoxes(), intersectionPoint, intersectionNormal);

    if(input.leftMousePressed){
        initialGridSize = this->gridWidget->getGridData().getGridSize();
        initialDragNormal = intersectionNormal;
    }


    float3 dragVector = directionalDrag.projectedLinearDrag(input, intersectionPoint, intersectionNormal, gridWidget);
    
    
    // * 2 because size is halfed when centered
    float amountAlongNormal = float3::dot(dragVector * 2, initialDragNormal);
    float3 resizeAxis = float3::abs(initialDragNormal);
    float3 newSize = initialGridSize + resizeAxis * amountAlongNormal;
    

    if(input.leftMouseDown){

        this->gridWidget->getGridData().setSize(newSize);
    }


};

