#include "interaction_util.h"

#include "color_utils.h"
#include "graphics_data.h"
#include "user_input.h"
#include "base_widget.h"
#include "ray_utils.h"

InteractionUtil::InteractionUtil(){
    
}

void InteractionUtil::LinearDrag(UserInput* input, BaseWidget* widget, 
    float3* dragDelta, float3* dragTotal, 
    float3* initNormal, float3* initLocalNormal,
    float3* initDirection, GraphicsData* debugData){


    if(input->leftMousePressed){
        float3 intersection;
        float3 intersectionNormal;
        float3 intersectionLocalNormal;

        RayUtils::IntersectsOBBs(
            input->mouseRay,
            widget->GetOBBs(),
            &intersection,
            &intersectionNormal,
            &intersectionLocalNormal);

        dragStart3D = intersection;

        if(initDirection){
            dragStartDirection = *initDirection;
        }else{
            dragStartDirection = intersectionNormal;
        }
        dragStartNormal = intersectionNormal;
        dragStartLocalNormal = intersectionLocalNormal;

        previousDragVector = float3::Zero;
    }

    if(input->leftMouseDown){
        float3 closestPointToDirectionLine = closestPointOnLine(dragStart3D, dragStartDirection, input->mouseRay);

        float3 dragVector = closestPointToDirectionLine - dragStart3D;

        if(dragDelta){
            *dragDelta = dragVector - previousDragVector;
        }

        if(dragTotal){
            *dragTotal = dragVector;
        }

        if(initNormal){
            *initNormal = dragStartNormal;
        }

        if(initLocalNormal){
            *initLocalNormal = dragStartLocalNormal;
        }

        if(debugData){
            debugData->Add(
                Graphics::Arrow(float3::normalize(dragVector), dragStart3D, Colors::Yellow, float3::length(dragVector))
            );
        }

        previousDragVector = dragVector;
    }

}

float3 InteractionUtil::closestPointOnLine(float3 lineStart, float3 lineDir, ray ray)
{
    const float3 p1 = lineStart;
    const float3 d1 = lineDir;

    const float3 p2 = ray.origin;
    const float3 d2 = ray.dir;

    const float a = float3::dot(d1, d1);
    const float b = float3::dot(d1, d2);
    const float c = float3::dot(d2, d2);

    const float3 r = p1 - p2;
    const float d = float3::dot(d1, r);
    const float e = float3::dot(d2, r);

    const float denom = a * c - b * b;

    float t;

    if (std::fabs(denom) > 1e-8f)
        t = (b * e - c * d) / denom;
    else
        t = float3::dot(p2 - p1, d1) / a;

    return p1 + d1 * t;
}