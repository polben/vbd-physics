#include "base_widget.h"
#include "user_input.h"

bool BaseWidget::parentOk() const {
    return parentedTransform != nullptr;
}

Transform* BaseWidget::getParent() const {
    return parentedTransform;
}

GraphicsData BaseWidget::getRenderData(
    UserInput* input
) {
    GraphicsData drawData;

    drawData.Add(temporaryDrawData);
    temporaryDrawData.dropData();

    GraphicsData widgetData =
        onGetRenderData(input);

    drawData.Add(widgetData);

    return drawData;
}

void BaseWidget::addDrawData(GraphicsData additionalData) {
    temporaryDrawData.Add(additionalData);
}

int BaseWidget::GetPrecedence(){
    return precedence;
}