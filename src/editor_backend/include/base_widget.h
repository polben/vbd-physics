#pragma once

#include "input.h"
#include "line_utils.h"
#include <vector>
#include <algorithm>
#include "color_utils.h"

class Transform;

class BaseWidget {
public:
    BaseWidget(Transform* transform) {
        parentedTransform = transform;
    }

    bool parentOk() {
        return parentedTransform != nullptr;
    }

    Transform* getParent()  const{
        return parentedTransform;
    }

    int interact(Input& input) {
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

    LineUtils::LineData getRenderData(
        bool showBoundingBoxes,
        float deltaTime
    ) {
        // Prefer explicit render deltaTime.
        // This makes the animation independent from interact() timing.
        lastDeltaTime = deltaTime;

        LineUtils::LineData drawData;

        drawData += temporaryDrawData;
        temporaryDrawData.clear();

        LineUtils::LineData widgetData =
            onGetRenderData(showBoundingBoxes);

        drawData += widgetData;

        if (interactionAnimationTime > 0.0f && !widgetData.empty()) {
            drawData += makeInteractionAnimation(widgetData);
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

    // widget selector needs to access this
    virtual std::vector<aabb> onGetBoundingBoxes() = 0;

protected:
    void addToTemporaryDrawData(LineUtils::LineData lineData) {
        temporaryDrawData += lineData;
    }

    virtual int onInteract(Input& input) = 0;
    virtual LineUtils::LineData onGetRenderData(bool showBoundingBoxes) = 0;

private:
    Transform* parentedTransform;
    LineUtils::LineData temporaryDrawData;

    // True while this widget is considered selected/active.
    //
    // This is derived purely from whether interact() is called.
    bool interactionActive = false;

    // Set true by interact().
    // Cleared at the end of getRenderData().
    bool interactionTouchedThisFrame = false;

    float lastDeltaTime = 0.0f;

    float interactionAnimationTime = 0.0f;
    float interactionAnimationDuration = 0.33f;

private:
    void startInteractionAnimation() {
        interactionAnimationTime = interactionAnimationDuration;
    }

    void cancelInteractionAnimation() {
        interactionAnimationTime = 0.0f;
    }

    void updateInteractionAnimation(float deltaTime) {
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

    LineUtils::LineData makeInteractionAnimation(
        const LineUtils::LineData& source
    ) const {
        LineUtils::LineData result;

        if (source.positions.empty()) {
            return result;
        }

        const float progress =
            1.0f - interactionAnimationTime / interactionAnimationDuration;

        const float clampedProgress =
            std::clamp(progress, 0.0f, 1.0f);

        // Scale from 1.1 down to 1.0.
        const float scale =
            lerp(1.1f, 1.0f, clampedProgress);

        const float3 center =
            calculateCenterOfMass(source);

        result.positions.reserve(source.positions.size());
        result.colors.reserve(source.positions.size());

        for (const float3& position : source.positions) {
            const float3 scaledPosition =
                center + (position - center) * scale;

            result.positions.push_back(scaledPosition);
            result.colors.push_back(Colors::Yellow);
        }

        return result;
    }

    static float3 calculateCenterOfMass(
        const LineUtils::LineData& source
    ) {
        float3 center = float3(0.0f);

        for (const float3& position : source.positions) {
            center = center + position;
        }

        return center / static_cast<float>(source.positions.size());
    }

    static float lerp(float a, float b, float t) {
        return a + (b - a) * t;
    }
};