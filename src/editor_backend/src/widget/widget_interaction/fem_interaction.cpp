#include "widget/widget_interaction/fem_interaction.h"
#include "editor/ray_utils.h"
#include "fem/fem_data.h"
#include "graphics_data.h"
#include "widget/widget_interaction/directional_drag.h"

#include "widget/widgets/fem_widget.h"


FemInteraction::FemInteraction(FemWidget* femWidget) : BaseInteraction(){
    this->femWidget = femWidget;
}

void FemInteraction::update(Input& input){

    /*float3 intersectionPoint;
    float3 intersectionNormal;
    float3 localNormal;

    bool intersectsGrid = RayUtils::IntersectsOBBs(
        input.mouseRay, 
        femWidget->onGetBoundingBoxes(), 
        &intersectionPoint,
        &intersectionNormal,
        &localNormal
    );

    float3 dragDelta;


    float3 dragVector = directionalDrag.projectedLinearDrag(input, intersectionPoint, intersectionNormal, dragDelta, femWidget);

    

    FemData& widgetData = femWidget->GetData();

    std::cout << widgetData.GetStretch() << std::endl;
    std::cout << dragDelta << std::endl;
    widgetData.Stretch(dragDelta);*/



}