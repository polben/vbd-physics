#include "widget/widgets/base_widget.h"

#include "color_utils.h"

#include <algorithm>
#include <cmath>

BaseWidget::BaseWidget(Transform* transform) {
    parentedTransform = transform;
}

BaseWidget::~BaseWidget() {
}

bool BaseWidget::parentOk() const {
    return parentedTransform != nullptr;
}

Transform* BaseWidget::getParent() const {
    return parentedTransform;
}

int BaseWidget::interact(Input& input) {
    // Store delta time from input so rendering can advance the animation.
    lastDeltaTime = input.deltaTime;

    // This is the key:
    //
    // If interact() is called, this widget is currently selected /
    // hovered / active according to the selector.
    interactionTouchedThisFrame = true;

    // Start animation only on the transition:
    //
    // not interacted last frame -> interacted this frame
    //
    // This prevents the animation from restarting every frame while the
    // same widget remains selected.
    if (!interactionActive) {
        interactionActive = true;
        startInteractionAnimation();
    }

    return onInteract(input);
}

GraphicsData BaseWidget::getRenderData(
    bool showBoundingBoxes,
    float deltaTime
) {
    totalDt += deltaTime;
    rgb = float3(0.5f) + 0.5f * float3(
        sin(totalDt),
        sin(totalDt + 2.094f),
        sin(totalDt + 4.188f)
    );

    // Prefer explicit render deltaTime.
    // This makes the animation independent from interact() timing.
    lastDeltaTime = deltaTime;

    GraphicsData drawData;

    drawData.Add(temporaryDrawData);
    temporaryDrawData.dropData();

    GraphicsData widgetData =
        onGetRenderData(showBoundingBoxes);

    drawData.Add(widgetData);

    if (interactionAnimationTime > 0.0f && widgetData.hasData()) {
        drawData.Add(makeInteractionAnimation(widgetData));
    }

    updateInteractionAnimation(deltaTime);

    // End-of-frame interaction bookkeeping.
    //
    // If interact() was not called this frame, then this widget is no
    // longer selected. Cancel any unfinished animation immediately.
    if (!interactionTouchedThisFrame && interactionActive) {
        interactionActive = false;
        cancelInteractionAnimation();
    }

    // Reset for the next frame.
    interactionTouchedThisFrame = false;

    return drawData;
}

void BaseWidget::addDrawData(GraphicsData additionalData) {
    temporaryDrawData.Add(additionalData);
}



void BaseWidget::startInteractionAnimation() {
    interactionAnimationTime = interactionAnimationDuration;
}

void BaseWidget::cancelInteractionAnimation() {
    interactionAnimationTime = 0.0f;
}

void BaseWidget::updateInteractionAnimation(float deltaTime) {
    if (interactionAnimationTime <= 0.0f) {
        return;
    }

    const float safeDeltaTime =
        std::clamp(deltaTime, 0.0f, 0.1f);

    interactionAnimationTime -= safeDeltaTime;

    if (interactionAnimationTime < 0.0f) {
        interactionAnimationTime = 0.0f;
    }
}

GraphicsData BaseWidget::makeInteractionAnimation(
    const GraphicsData& source
) const {
    GraphicsData result;

    if (!source.hasData()) {
        return result;
    }

    const float progress =
        1.0f - interactionAnimationTime / interactionAnimationDuration;

    const float clampedProgress =
        std::clamp(progress, 0.0f, 1.0f);

    // Scale from 1.1 down to 1.0.
    const float scale =
        lerp(1.1f, 1.0f, clampedProgress);

    const float3 center = source.com();

    for (const LineData& line : source.lines) {
        const float3 scaledPositionA =
            center + (line.a - center) * scale;

        const float3 scaledPositionB =
            center + (line.b - center) * scale;

        result.addLine(scaledPositionA, scaledPositionB, Colors::Yellow);
    }

    /*
        result.positions.reserve(source.positions.size());
        result.colors.reserve(source.positions.size());

        for (const float3& position : source.positions) {
            const float3 scaledPosition =
                center + (position - center) * scale;

            result.positions.push_back(scaledPosition);
            result.colors.push_back(Colors::Yellow);
        }
    */

    return result;
}

float BaseWidget::lerp(float a, float b, float t) {
    return a + (b - a) * t;
}