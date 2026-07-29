#pragma once

#include "base_interaction.h"
#include "fem/fem_data.h"
#include "graphics_data.h"
#include "tracable.h"
#include "user_input.h"
#include <memory>

class Transform;

class BaseWidget : public Tracable {
public:
    explicit BaseWidget(Transform* transform, int precedence);
    virtual ~BaseWidget();

    void addDrawData(GraphicsData additionalData);
    virtual FemData GetPhysicsData() = 0;

    void Interact(UserInput* input);
    
protected:

    virtual GraphicsData onGetRenderData(bool showBoundingBoxes) = 0;
    virtual std::unique_ptr<BaseInteraction> createInteraction() = 0;

public:

    bool parentOk() const;
    Transform* getParent() const;
    GraphicsData getRenderData(
        bool showBoundingBoxes,
        float deltaTime
    );
    int GetPrecedence();

    std::unique_ptr<BaseInteraction>& GetInteraction();

private:
    Transform* parentedTransform;
    GraphicsData temporaryDrawData;
    std::unique_ptr<BaseInteraction> widgetInteraction;
private:
    int precedence;
};