#pragma once

#include "base_interaction.h"

class GridWidget;

class GridInteraction : public BaseInteraction{
public:

    GridInteraction(GridWidget* widget);

    void onInteract(UserInput* input) override;

private:
    GridWidget* gridWidget;

    float3 initialGridSize;
    float3 initialDragNormal;
    float3 initialLocalNormal;
};

