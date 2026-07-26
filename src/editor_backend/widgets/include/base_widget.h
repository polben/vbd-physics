#pragma once

#include "fem/fem_data.h"
#include "graphics_data.h"
#include "user_input.h"

#include <vector>

class Transform;

class BaseWidget {
public:
    explicit BaseWidget(Transform* transform, int precedence);
    virtual ~BaseWidget();

    // widget selector needs to access this
    virtual std::vector<obb> onGetBoundingBoxes() = 0;

    virtual FemData GetPhysicsData() = 0;
    
protected:

    virtual int onInteract(UserInput* input) = 0;
    
    virtual GraphicsData onGetRenderData(bool showBoundingBoxes) = 0;

    
public:

    void addDrawData(GraphicsData additionalData);

    bool parentOk() const;

    Transform* getParent() const;

    int interact(UserInput* input);
    int interact2D(UserInput* input);

    GraphicsData getRenderData(
        bool showBoundingBoxes,
        float deltaTime
    );

    int GetPrecedence(){
        return precedence;
    }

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

    bool visible = true;

private:
    void startInteractionAnimation();

    void cancelInteractionAnimation();

    void updateInteractionAnimation(float deltaTime);

    GraphicsData makeInteractionAnimation(
        const GraphicsData& source
    ) const;

    static float lerp(float a, float b, float t);

    int precedence;
};