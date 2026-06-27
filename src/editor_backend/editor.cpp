#include "editor.h"

#include <iostream>
#include <memory>

#include "axis_widget.h"
#include "base_widget.h"
#include "camera.h"
#include "grid_widget.h"
#include "line_utils.h"
#include "scalars_math.h"
#include "transform.h"
#include "input.h"

Editor::Editor() {
    std::cout << "Editor created" << std::endl;

    auto t1 = std::make_unique<Transform>();

    transforms.push_back(std::move(t1));

    auto t2 = std::make_unique<Transform>();
    t2->setPosition(float3::One);

    t2->addWidget<GridWidget>();
    
    transforms.push_back(std::move(t2));


}

LineUtils::LineData Editor::getDrawData(Input& input){
    LineUtils::LineData editorRenderData;

    for (const std::unique_ptr<Transform>& transform : transforms) {
        editorRenderData += transform->drawWidgets(input, this->showWidgetBoundingBoxes);
    }

    return editorRenderData;
}

void Editor::update(Input& input, Camera* camera) {
    std::cout << "Editor updating" << std::endl;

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