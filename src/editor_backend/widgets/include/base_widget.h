#pragma once

#include "base_interaction.h"
#include "fem_data.h"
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
    
    template<typename WidgetType>
    WidgetType* IsWidget(){
        WidgetType* specificType = dynamic_cast<WidgetType*>(this);
        return specificType;
    }

protected:

    virtual GraphicsData onGetRenderData(UserInput* userInput) = 0;
    virtual std::unique_ptr<BaseInteraction> createInteraction() = 0;

public:

    bool parentOk() const;
    Transform* getParent() const;
    GraphicsData getRenderData(
        UserInput* input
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