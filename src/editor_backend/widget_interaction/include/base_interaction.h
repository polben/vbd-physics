#pragma once

#include "interaction_util.h"
#include "user_input.h"

class BaseWidget;

class BaseInteraction{

public:
    BaseInteraction(BaseWidget* widget);
    ~BaseInteraction();

    virtual void update(UserInput* input) = 0;

    BaseWidget* GetWidget(){
        return widget;
    }


protected:
    InteractionUtil& GetInteractionUtil(){
        return interactionUtil;
    }

private:
    BaseWidget* widget;
    InteractionUtil interactionUtil;

};