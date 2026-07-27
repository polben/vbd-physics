#include "base_widget.h"

bool BaseWidget::parentOk() const {
    return parentedTransform != nullptr;
}

Transform* BaseWidget::getParent() const {
    return parentedTransform;
}

GraphicsData BaseWidget::getRenderData(
    bool showBoundingBoxes,
    float deltaTime
) {
    GraphicsData drawData;

    drawData.Add(temporaryDrawData);
    temporaryDrawData.dropData();

    GraphicsData widgetData =
        onGetRenderData(showBoundingBoxes);

    drawData.Add(widgetData);

    return drawData;
}

void BaseWidget::addDrawData(GraphicsData additionalData) {
    temporaryDrawData.Add(additionalData);
}

int BaseWidget::GetPrecedence(){
    return precedence;
}