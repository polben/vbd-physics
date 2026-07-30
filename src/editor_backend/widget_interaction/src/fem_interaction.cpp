#include "fem_interaction.h"

#include "fem_widget.h"


FemInteraction::FemInteraction(FemWidget* femWidget) : BaseInteraction(femWidget){
    this->femWidget = femWidget;
}

void FemInteraction::onInteract(UserInput* input){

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