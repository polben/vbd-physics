#include "base_interaction.h"

#include "base_widget.h"

BaseInteraction::BaseInteraction(BaseWidget* owningWidget){
    this->widget = owningWidget;
}

BaseInteraction::~BaseInteraction() = default;