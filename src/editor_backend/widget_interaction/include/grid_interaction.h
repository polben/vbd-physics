#pragma once

#include "base_interaction.h"
#include "directional_drag.h"

class GridWidget;

class GridInteraction : BaseInteraction{
public:

    GridInteraction(GridWidget* widget);

    void update(UserInput* input) override;

private:
    GridWidget* gridWidget;

    DirectionalDrag directionalDrag;

    float3 initialGridSize;
    float3 initialDragNormal;
    float3 initialLocalNormal;
};

