#pragma once

#include "base_interaction.h"
#include "color_utils.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "user_input.h"

class RotationInteraction : public BaseInteraction{

public:

    RotationInteraction(BaseWidget* owningWidget);

    void onInteract(UserInput* input) override;

private:

    GraphicsData drawArc(quaternion deltaRotation, float3 localStartPoint, float3 arcColor = Colors::Yellow, int resolution = 32);

private:
    float3 startIntersection;
    quaternion startRotation;
    bool drag = false;
};