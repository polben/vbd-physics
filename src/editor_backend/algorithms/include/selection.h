#pragma once

#include "tracable.h"
#include "user_input.h"
#include <vector>

class SelectionData{
public:
    std::vector<float3> intersectionPoints;
    std::vector<float> intersectionDistances;
    std::vector<float3> intersectionNormals;
    std::vector<float3> intersectionLocalNormals;
    std::vector<Tracable*> intersectedTracables;
};

class Selection{

public:

    virtual Tracable* Select(SelectionData& selectionData, UserInput* userInput) = 0;

};

