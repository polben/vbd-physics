#pragma once

#include "interaction_util.h"
#include "user_input.h"

class BaseWidget;

class BaseInteraction{

public:
    BaseInteraction(BaseWidget* widget);
    ~BaseInteraction();


    BaseWidget* GetWidget(){
        return widget;
    }

    void Interact(UserInput* input);

protected:
    virtual void onInteract(UserInput* input) = 0;

    InteractionUtil& GetInteractionUtil(){
        return interactionUtil;
    }

private:
    BaseWidget* widget;
    InteractionUtil interactionUtil;

    bool firstInteraction = true;

    using Clock = std::chrono::steady_clock;

    bool interacting = false;
    Clock::time_point interactionStart;

    float GetInteractionTime() const;

    static constexpr auto InteractionTimeout = std::chrono::milliseconds(100);


    Clock::time_point animationStart{};
    Clock::time_point lastInteract{};

    bool animationPlaying = false;

    static constexpr float AnimationDuration = 0.25f; // seconds
};