#include "base_interaction.h"
#include "base_widget.h"
#include "user_input.h"
#include <memory>

BaseWidget::BaseWidget(Transform* transform, int precedence) {
    parentedTransform = transform;
    this->precedence = precedence;

}

BaseWidget::~BaseWidget() {
}

void BaseWidget::Interact(UserInput* input){
    std::unique_ptr<BaseInteraction>& interaction = GetInteraction();
    if(interaction){
        interaction->Interact(input);
    }
}

std::unique_ptr<BaseInteraction>& BaseWidget::GetInteraction(){
    if(!widgetInteraction){
        widgetInteraction = std::move(createInteraction());
    }

    return widgetInteraction;
}