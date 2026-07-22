#pragma once

#include "fem/fem_data.h"
#include "graphics_data.h"
#include "graphics_primitives.h"
#include "editor/input.h"

#include <memory>
#include <vector>

class Transform;

class BaseWidget {
public:
    explicit BaseWidget(Transform* transform);
    virtual ~BaseWidget();

    bool parentOk() const;

    Transform* getParent() const;

    int interact(Input& input);

    GraphicsData getRenderData(
        bool showBoundingBoxes,
        float deltaTime
    );

    // widget selector needs to access this
    virtual std::vector<obb> onGetBoundingBoxes() = 0;

    void addDrawData(GraphicsData additionalData);
    
    virtual FemData GetPhysicsData() = 0;

protected:

    virtual int onInteract(Input& input) = 0;
    virtual GraphicsData onGetRenderData(bool showBoundingBoxes) = 0;

    float3 rgb = float3::One;

private:
    Transform* parentedTransform;
    GraphicsData temporaryDrawData;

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

    float totalDt = 0.0f;

private:
    void startInteractionAnimation();

    void cancelInteractionAnimation();

    void updateInteractionAnimation(float deltaTime);

    GraphicsData makeInteractionAnimation(
        const GraphicsData& source
    ) const;

    static float lerp(float a, float b, float t);
};