#include "editor.h"

#include <iostream>
#include <memory>
#include <vector>

#include "app.h"
#include "editor_window.h"
#include "fem/fem_data.h"
#include "opengl_context.h"
#include "selection_click_trough.h"
#include "simulation_window.h"
#include "base_widget.h"
#include "camera.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "transform.h"
#include "transform_tracer.h"
#include "user_input.h"
#include "grid_widget.h"

#include "widget_tracer.h"

Editor::Editor(Application* app, EditorWindow* editorWindow) {

    this->widgetTracer = std::make_unique<WidgetTracer>();
    
    this->transformSelectionLogic = std::make_unique<SelectionClickThrough>();
    this->transformTracer = std::make_unique<TransformTracer>();
    
    this->editorWindow = editorWindow;
    this->app = app;
    
}


void Editor::update(UserInput* input, Camera* camera, GraphicsData* editorData, GraphicsData* debugData) {
    
    

    Transform* selectedTransform = transformTracer->Select(
        transforms, 
        input, 
        transformSelectionLogic, 
        debugData);

    

    if(selectedTransform){
        int oldPrecedence = selectedTransform->GetPrecedence();
        int maxPrecedence = selectedTransform->GetMaxPrecedence();

        int newPrecedence = oldPrecedence;

        if(input->scrolledUp && selectedTransform){
            newPrecedence += 1;

        }

        if(input->scrolledDown && selectedTransform){
            newPrecedence -= 1;
        }

        if(newPrecedence < 0){
            newPrecedence = maxPrecedence - 1;
        }

        if(newPrecedence > maxPrecedence){
            newPrecedence = 0;
        }

        selectedTransform->SetPrecedence(newPrecedence);
        
        std::cout << selectedTransform->GetPrecedence() << std::endl;
    }

    if(selectedTransform != nullptr){



        std::vector<BaseWidget*> selectedWidgets;

        for(std::unique_ptr<BaseWidget>& widget : selectedTransform->getWidgets() ){
            if(widget->GetPrecedence() == selectedTransform->GetPrecedence()){
                selectedWidgets.push_back(widget.get());
            }
        }

        
        if(!selectedWidgets.empty()){

            for (std::unique_ptr<Transform>& transform : transforms) {
                transform->input(input, selectedWidgets);
            }
        }
    }

    for (std::unique_ptr<Transform>& transform : transforms)
    {
        transform->RemovePendingWidgets();
    }

    if (input->isReleased("e")) {
        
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

    if (input->isReleased("t")) {
        
        AddTransform(float3::Zero);
    }

    if(editorData){
        for (const std::unique_ptr<Transform>& transform : transforms) {
            
            editorData->Add(transform->drawWidgets(input, transform->GetPrecedence(), this->showWidgetBoundingBoxes));
        }
    }

}

Transform* Editor::AddTransform(float3 position){
    auto transform = std::make_unique<Transform>();
    transform->setPosition(position);

    transform->addWidget<GridWidget>(2);

    transforms.push_back(std::move(transform));    

    return transforms.back().get();
}