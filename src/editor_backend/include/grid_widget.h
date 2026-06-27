#pragma once

#include "base_widget.h"
#include "color_utils.h"
#include "line_utils.h"
#include "transform.h"
#include <iostream>
#include <vector>

class GridWidget : public BaseWidget{
public:
    explicit GridWidget(Transform* parent)
        : BaseWidget(parent)
    {
        
        std::cout << "adding a grid widget" << std::endl;
    }

    LineUtils::LineData onGetRenderData(bool showBoundingBoxes) override{
        Transform* parentTransform = getParent();
        return LineUtils::boundingBox(parentTransform->getPosition() - float3::One, parentTransform->getPosition() + float3::One, Colors::Orange);

    }
    std::vector<aabb> onGetBoundingBoxes() override{
        Transform* parentTransform = getParent();
        return {aabb(parentTransform->getPosition() - float3::One, parentTransform->getPosition() + float3::One)};
    }

    int onInteract(Input& input) override{
        return 0;
    };
    
private:
    int a = 0;
};