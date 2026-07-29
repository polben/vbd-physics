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

std::unique_ptr<BaseInteraction> ScaleWidget::createInteraction() {
    return nullptr;
};


FemData ScaleWidget::GetPhysicsData(){
    return FemData();
};

std::vector<obb> ScaleWidget::GetOBBs() {
    return {};
};

GraphicsData ScaleWidget::onGetRenderData(bool showBoundingBoxes) {
    GraphicsData g;

    g.Add(Graphics::Box(getParent()->getPosition()-float3::One, getParent()->getPosition()+float3::One, Colors::RGB));

    return g;
};
