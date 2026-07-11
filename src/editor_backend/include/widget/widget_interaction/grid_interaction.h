#pragma once

#include "widget/widget_interaction/base_interaction.h"
#include "widget/widget_interaction/directional_drag.h"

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
    float3 initialLocalNormal;
};

