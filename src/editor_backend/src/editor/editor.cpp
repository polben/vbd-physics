#include "editor/editor.h"

#include <iostream>
#include <memory>

#include "widget/widgets/axis_widget.h"
#include "widget/widgets/base_widget.h"
#include "camera.h"
#include "graphics_data.h"
#include "widget/widgets/grid_widget.h"
#include "line_utils.h"
#include "scalars_math.h"
#include "editor/transform.h"
#include "editor/input.h"

Editor::Editor() {
    std::cout << "Editor created" << std::endl;

    //auto t1 = std::make_unique<Transform>();

    //transforms.push_back(std::move(t1));

    auto t2 = std::make_unique<Transform>();
    t2->setPosition(float3::One);

    t2->addWidget<GridWidget>();

    transforms.push_back(std::move(t2));


}

GraphicsData Editor::getDrawData(Input& input){
    GraphicsData editorRenderData;

    for (const std::unique_ptr<Transform>& transform : transforms) {
        editorRenderData.Add(transform->drawWidgets(input, this->showWidgetBoundingBoxes));
    }

    return editorRenderData;
}

void Editor::update(Input& input, Camera* camera) {

    if(camera != nullptr){
        input.mouseRay = camera->screenPointToRay(input.mousePosition.x, input.mousePosition.y);
    }
    
    std::vector<BaseWidget*> selectedWidgets = selector.trace(input, transforms);
 
    if(selectedWidgets[0] != nullptr){ // could trace agains multiple objects, but it only make sense to trace for one for now

        for (std::unique_ptr<Transform>& transform : transforms) {
            transform->input(input, selectedWidgets);
        }
    }
}