#include "editor/editor.h"

#include <iostream>
#include <memory>
#include <vector>

#include "app.h"
#include "editor_window.h"
#include "fem/fem_data.h"
#include "opengl_context.h"
#include "simulation_window.h"
#include "widget/widgets/axis_widget.h"
#include "widget/widgets/base_widget.h"
#include "camera.h"
#include "graphics_data.h"
#include "widget/widgets/fem_widget.h"
#include "widget/widgets/grid_widget.h"
#include "line_utils.h"
#include "scalars_math.h"
#include "editor/transform.h"
#include "editor/input.h"

Editor::Editor(Application* app, EditorWindow* editorWindow) {

    this->editorWindow = editorWindow;

    std::cout << "Editor created" << std::endl;

    FemData testData = FemData::TestData(float3::Zero);
    FemData testData2 = FemData::TestData(float3::Zero);

    auto t1 = std::make_unique<Transform>();
    t1->addWidget<FemWidget>(&testData);
    t1->setPosition(float3(0,0.1,0));
    transforms.push_back(std::move(t1));

    auto t2 = std::make_unique<Transform>();
    t2->addWidget<FemWidget>(&testData2);

    t2->setPosition(float3(0,1.5,0));
    transforms.push_back(std::move(t2));

    this->app = app;
    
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

    if (input.isReleased("e")) {
        
        SimulationWindow* simWindow = (SimulationWindow*)app->AddContext<SimulationWindow>(app);

        simWindow->SetCameraView(editorWindow->getCamera());
        physics = simWindow->GetPhysics();



        for(std::unique_ptr<Transform>& transform : transforms){
            std::vector<std::unique_ptr<BaseWidget>>& widets = transform->getWidgets();
            for(const std::unique_ptr<BaseWidget>& widget : widets){
                FemData data = widget->GetPhysicsData();
                if(!data.IsNull()){
                    physics->AddBody(data);
                }
            }
        }
    }
}