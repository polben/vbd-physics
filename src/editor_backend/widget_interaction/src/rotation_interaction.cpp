#include "rotation_interaction.h"
#include "base_interaction.h"
#include "base_widget.h"
#include "color_utils.h"
#include "graphics_data.h"
#include "rotation_widget.h"
#include "scalars_math.h"
#include "user_input.h"

#include "transform.h"

#include "ray_utils.h"

RotationInteraction::RotationInteraction(BaseWidget* widget) : BaseInteraction(widget){

}

void RotationInteraction::update(UserInput* input){

    RotationWidget* widget = (RotationWidget*)GetWidget();

    float radius = widget->GetRadius();

    float3 intersectionPoint;
    float3 intersectionNormal;
    bool intersected;

    auto transform = widget->getParent();

    RayUtils::ClosestPointOnSphere(input->mouseRay, transform->getPosition(), radius, &intersectionPoint, &intersectionNormal, &intersected);

    float3 localIntersection = intersectionPoint - transform->getPosition();


    if(intersected && input->leftMousePressed){
        startRotation = transform->getRotation();
        startIntersection = localIntersection;
    }

    if(input->leftMouseDown)
    {
        float3 dir = localIntersection - startIntersection;
        
        quaternion deltaRotation =
            quaternion::fromTo(startIntersection, localIntersection);

        transform->setRotation(deltaRotation * startRotation);

        widget->addDrawData(
            drawArc(deltaRotation, startIntersection)
        );
    }

}

GraphicsData RotationInteraction::drawArc(
    quaternion deltaRotation,
    float3 localStartPoint,
    float3 arcColor,
    int resolution)
{
    GraphicsData arc;

    auto transform = GetWidget()->getParent();
    float3 center = transform->getPosition();

    float3 previous = localStartPoint;

    for (int i = 1; i <= resolution; ++i)
    {
        float t = (float)i / resolution;

        quaternion q = quaternion::slerp(
            quaternion::identity(),
            deltaRotation,
            t
        );

        float3 current = q * localStartPoint;

        // Draw every other segment.
        if (i & 1)
        {
            arc.addLine(
                previous + center,
                current + center,
                arcColor
            );
        }

        previous = current;
    }

    return arc;
}