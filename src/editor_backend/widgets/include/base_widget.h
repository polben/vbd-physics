#pragma once

#include "fem/fem_data.h"
#include "graphics_data.h"
#include "tracable.h"
#include "user_input.h"

class Transform;

class BaseWidget : public Tracable {
public:
    explicit BaseWidget(Transform* transform, int precedence);
    virtual ~BaseWidget();

    void addDrawData(GraphicsData additionalData);
    virtual FemData GetPhysicsData() = 0;

    
protected:

    virtual int onInteract(UserInput* input) = 0;
    virtual GraphicsData onGetRenderData(bool showBoundingBoxes) = 0;

    
public:

    bool parentOk() const;
    Transform* getParent() const;
    int interact(UserInput* input);
    int interact2D(UserInput* input);
    GraphicsData getRenderData(
        bool showBoundingBoxes,
        float deltaTime
    );
    int GetPrecedence();

private:
    Transform* parentedTransform;
    GraphicsData temporaryDrawData;

private:
    int precedence;
};