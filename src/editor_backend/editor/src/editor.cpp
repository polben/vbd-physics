#include "editor.h"

#include <iostream>
#include <memory>
#include <vector>

#include "app.h"
#include "editor_window.h"
#include "fem/fem_data.h"
#include "opengl_context.h"
#include "simulation_window.h"
#include "base_widget.h"
#include "camera.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "transform.h"
#include "input.h"
#include "grid_widget.h"


Editor::Editor(Application* app, EditorWindow* editorWindow) {

    this->editorWindow = editorWindow;
    this->app = app;
    
}

GraphicsData Editor::getDrawData(Input& input){
    GraphicsData editorRenderData;

    for (const std::unique_ptr<Transform>& transform : transforms) {
        editorRenderData.Add(transform->drawWidgets(input, this->showWidgetBoundingBoxes));
    }

    return editorRenderData;
}

void Editor::update2D(Input& input, Camera* camera){


    if(camera != nullptr){
        input.mouseRay = camera->screenPointToRay(input.mousePosition.x, input.mousePosition.y);
    }
    
    std::vector<BaseWidget*> selectedWidgets = selector.trace(input, transforms);


    if(!selectedWidgets.empty()){ // could trace agains multiple objects, but it only make sense to trace for one for now
        for (std::unique_ptr<Transform>& transform : transforms) {
            transform->input2D(input, selectedWidgets);
        }
    }




    for (std::unique_ptr<Transform>& transform : transforms)
    {
        auto& widgetsToRemove = transform->getWidgetsToRemove();
        auto& transformWidgets = transform->getWidgets();

        for (BaseWidget* target : widgetsToRemove)
        {
            const auto it = std::find_if(
                transformWidgets.begin(),
                transformWidgets.end(),
                [target](const std::unique_ptr<BaseWidget>& widget)
                {
                    return widget.get() == target;
                }
            );

            if (it == transformWidgets.end())
            {
                std::cerr
                    << "Widget marked for removal was not found: "
                    << static_cast<void*>(target)
                    << '\n';

                continue;
            }

            transformWidgets.erase(it);
        }

        widgetsToRemove.clear();
    }
    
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

    if (input.isReleased("t")) {
        
        AddTransform(float3::Zero);
    }


}

Transform* Editor::AddTransform(float3 position){
    auto transform = std::make_unique<Transform>();
    transform->setPosition(position);

    transform->addWidget<GridWidget>();

    transforms.push_back(std::move(transform));    

    return transforms.back().get();
}