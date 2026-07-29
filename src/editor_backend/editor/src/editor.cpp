#include "editor.h"

#include <algorithm>
#include <iostream>
#include <memory>
#include <vector>

#include "app.h"
#include "color_utils.h"
#include "editor_window.h"
#include "fem/fem_data.h"
#include "fem_widget.h"
#include "grid_widget.h"
#include "opengl_context.h"
#include "selection_click_trough.h"
#include "simulation_window.h"
#include "base_widget.h"
#include "camera.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "tracable.h"
#include "transform.h"
#include "tracable_tracer.h"
#include "user_input.h"

#include "widget_selection.h"

#include "widget_tracer.h"

Editor::Editor(Application* app, EditorWindow* editorWindow) {

    this->widgetTracer = std::make_unique<WidgetTracer>();
    
    this->transformSelectionLogic = std::make_unique<SelectionClickThrough>();
    this->widgetSelectionLogic = std::make_unique<WidgetSelectionLogic>();

    this->tracer = std::make_unique<TracableTracer>();
    
    this->editorWindow = editorWindow;
    this->app = app;
    
}


void Editor::update(UserInput* input, Camera* camera, GraphicsData* editorData, GraphicsData* debugData) {
    
    std::vector<Tracable*> tracableTransforms;
    for(std::unique_ptr<Transform>& transform : transforms){
        tracableTransforms.push_back(transform.get());
    }

    Transform* selectedTransform = (Transform*)tracer->Select(
        tracableTransforms, 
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

        if(debugData){
        }
    }

    

    if(selectedTransform){

        std::vector<Tracable*> interactingWidgets;

        for(std::unique_ptr<BaseWidget>& widget : selectedTransform->getWidgets()){

            if(widget->GetPrecedence() == selectedTransform->GetPrecedence()){
                interactingWidgets.push_back(widget.get());
            }

           
        }

        

        Tracable* interactingWidget = (Tracable*)tracer->Select(interactingWidgets, input, widgetSelectionLogic);
        
        if(interactingWidget){
            ((BaseWidget*)interactingWidget)->Interact(input);

            if(debugData){
                std::vector<obb> widgetObbs = interactingWidget->GetOBBs();
                for(obb& ob : widgetObbs){
                    //debugData->Add(Graphics::Box(ob));
                }
            }
        }


    }

    for (std::unique_ptr<Transform>& transform : transforms)
    {
        transform->RemovePendingWidgets();
    }

    std::vector<BaseWidget*> displayWidgets;

    for(std::unique_ptr<Transform>& transform : transforms){

        for(std::unique_ptr<BaseWidget>& widget : transform->getWidgets()){

            FemWidget* femWidget = dynamic_cast<FemWidget*>(widget.get());
            if(femWidget){
                displayWidgets.push_back(femWidget);
            }
        }
    }

    for(BaseWidget* displayWidget : displayWidgets){
        if(false && editorData){
            editorData->Add(displayWidget->getRenderData(
                showWidgetBoundingBoxes, input->deltaTime));
        }
    }

    if(editorData){
        for(const std::unique_ptr<Transform>& transform : transforms){

            aabb transformBound = ((Tracable*)transform.get())->TotalAABB();
            float3 sizeHalf = transformBound.Size() / 2;
            float maxR = std::max(sizeHalf.x, std::max(sizeHalf.y, sizeHalf.z));

            editorData->Add(Graphics::Sphere(transform->getPosition(), maxR));


            if(selectedTransform && transform.get() == selectedTransform){
                for(std::unique_ptr<BaseWidget>& widget : transform->getWidgets()){
                    if(widget->GetPrecedence() == transform->GetPrecedence()){
                        GraphicsData widgetGraphics = widget->getRenderData(showWidgetBoundingBoxes, input->deltaTime);
                        editorData->Add(widgetGraphics);
                        editorData->Add(Graphics::Sphere(transform->getPosition(), maxR * 0.9, Colors::Yellow));
                    }
                }
            }else {
                // editorData->Add(Graphics::Sphere(transformBound.Center(), maxR));
                // transparency, nametags
                for(std::unique_ptr<BaseWidget>& widget : transform->getWidgets()){
                    if(widget->GetPrecedence() == transform->GetPrecedence()){
                        GraphicsData widgetGraphics = widget->getRenderData(showWidgetBoundingBoxes, input->deltaTime);
                        editorData->Add(widgetGraphics);
                    }
                }
            }
        }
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
        
        FemData data = FemData::TestData(float3::Zero, 5, 5, 5);

        Transform* t = AddTransform<FemWidget>(float3::One * tracableTransforms.size());
        auto& widget = t->getWidgets().back();

        FemWidget* femWidget = (FemWidget*)widget.get();

        t->addWidget<GridWidget>(3);
        femWidget->SetData(data);

    }

    

}

