#include "base_widget.h"

BaseWidget::BaseWidget(Transform* transform, int precedence) {
    parentedTransform = transform;
    this->precedence = precedence;
}

BaseWidget::~BaseWidget() {
}

int BaseWidget::interact(UserInput* input) {


    return onInteract(input);
}
