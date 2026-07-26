#include "scale_widget.h"
#include "color_utils.h"
#include "fem/fem_data.h"
#include "graphics_data.h"
#include "base_widget.h"

#include "transform.h"

ScaleWidget::ScaleWidget(Transform* transform, int axisNumber, int precedence, FemData* initialData) : BaseWidget(transform, precedence){



}

ScaleWidget::~ScaleWidget(){

}

FemData ScaleWidget::GetPhysicsData(){
    return FemData();
};

std::vector<obb> ScaleWidget::onGetBoundingBoxes() {
    return {};
};

int ScaleWidget::onInteract(UserInput* input) {
    return 0;
};

GraphicsData ScaleWidget::onGetRenderData(bool showBoundingBoxes) {
    GraphicsData g;

    g.Add(Graphics::Box(getParent()->getPosition()-float3::One, getParent()->getPosition()+float3::One, Colors::RGB));

    return g;
};
