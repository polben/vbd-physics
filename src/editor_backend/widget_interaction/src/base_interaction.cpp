#include "base_interaction.h"

#include "base_widget.h"
#include "graphics_data.h"
#include "transform.h"

BaseInteraction::BaseInteraction(BaseWidget* owningWidget){
    this->widget = owningWidget;
}

BaseInteraction::~BaseInteraction() = default;

float BaseInteraction::GetInteractionTime() const
{
    if (!interacting)
        return 0.0f;

    return std::chrono::duration<float>(
        Clock::now() - interactionStart).count();
}

void BaseInteraction::Interact(UserInput* input)
{
    /*const auto now = Clock::now();

    // Restart if this is a fresh interaction.
    if (!animationPlaying || (now - lastInteract) > InteractionTimeout)
    {
        animationPlaying = true;
        animationStart = now;
    }

    lastInteract = now;

    float scale = 1.0f;

    if (animationPlaying)
    {
        float t = std::chrono::duration<float>(now - animationStart).count();

        if (t >= AnimationDuration)
        {
            animationPlaying = false;
        }
        else
        {
            float u = t / AnimationDuration; // 0..1

            // Smooth pulse.
            scale = 1.0f + 0.2f * std::sin(u * 3.1415);
        }
    }

    BaseWidget* widget = GetWidget();

    widget->addDrawData(
        widget->getRenderData(input)
            .Scale(widget->getParent()->getPosition(), scale));*/

    onInteract(input);
}