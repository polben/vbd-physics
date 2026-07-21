#pragma once



#include "widget/widgets/base_widget.h"
#include "color_utils.h"
#include "graphics_data.h"
#include "widget/widget_interaction/base_interaction.h"
#include "editor/input.h"
#include <iostream>

class DirectionalDrag{


public:
    DirectionalDrag(){


    }

    float3 projectedLinearDrag(Input& input, float3 currentIntersection, float3 currentDirection, float3& dragDelta, BaseWidget* targetWidget = nullptr){
        if(input.leftMousePressed){
            dragging = true;
            this->dragStart = currentIntersection;
            this->dragDir = currentDirection;
            //std::cout << "left mouse pressed" << std::endl;
        }

        if(input.leftMouseReleased){
            dragging = false;
        }

        if(!dragging || ray::equal(input.mouseRay, ray::NullRay())){
            return float3::Zero;
        }


        float3 closestPointOnDragLine = closestPointOnLine(dragStart, dragDir, input.mouseRay);
        
        float3 dragVector = closestPointOnDragLine - dragStart;

        dragDelta = previousDragVector - dragVector;
        previousDragVector = dragVector;

        if(targetWidget != nullptr){
            GraphicsData debugGraphics;

            debugGraphics.Add(Graphics::Arrow(float3::normalize(closestPointOnDragLine - dragStart), dragStart, Colors::White, float3::length(dragVector)));
            debugGraphics.addCircle(closestPointOnDragLine, 0.05f, Colors::Green);
            
            targetWidget->addDrawData(debugGraphics);
        }
        
        return dragVector;
    };

private:
    float3 closestPointOnLine(float3 lineStart, float3 lineDir, ray ray)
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

private:
    float3 dragStart;
    float3 dragDir;
    bool dragging = false;
    float3 previousDragVector;
};