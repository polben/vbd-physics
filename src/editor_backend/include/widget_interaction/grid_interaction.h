#pragma once

#include "widget_interaction/base_interaction.h"
#include "widget_interaction/directional_drag.h"

class GridWidget;

class GridInteraction : BaseInteraction{
public:

    GridInteraction(GridWidget* widget);

    void update(Input& input) override;

private:
    GridWidget* gridWidget;

    DirectionalDrag directionalDrag;

    float3 initialGridSize;
    float3 initialDragNormal;
};

