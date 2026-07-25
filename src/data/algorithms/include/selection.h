#pragma once

#include "transform.h"
#include "user_input.h"
#include <vector>

class SelectionData{
public:
    std::vector<float3> intersectionPoints;
    std::vector<float> intersectionDistances;
    std::vector<float3> intersectionNormals;
    std::vector<Transform*> intersectedTransforms;
};

class Selection{

public:

    virtual Transform* Select(SelectionData& selectionData, UserInput* userInput) = 0;

};

