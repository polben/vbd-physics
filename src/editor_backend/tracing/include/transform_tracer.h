#pragma once

#include "graphics_data.h"
#include "selection.h"
#include "user_input.h"
#include <memory>
#include <vector>
#include <iostream>

class Transform;

class TransformTracer{

public:
    TransformTracer();

    Transform* Select(std::vector<std::unique_ptr<Transform>>& transforms, UserInput* userInput, 
        std::unique_ptr<Selection>& selectionLogic,  GraphicsData* debugData = nullptr);



private:
    SelectionData IntersectTransforms(std::vector<std::unique_ptr<Transform>>& transforms, UserInput* userInput, 
        GraphicsData* debugData = nullptr);

    Transform* lastTracedTransform;
};