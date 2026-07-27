#pragma once

#include "graphics_data.h"
#include "selection.h"
#include "tracable.h"
#include "user_input.h"
#include <memory>
#include <vector>

class Transform;

class TracableTracer{

public:
    TracableTracer();

    Tracable* Select(const std::vector<Tracable*>& tracables, UserInput* userInput, 
        std::unique_ptr<Selection>& selectionLogic,  GraphicsData* debugData = nullptr);



private:
    SelectionData IntersectTracables(const std::vector<Tracable*>& tracables, UserInput* userInput, 
        GraphicsData* debugData = nullptr);
};