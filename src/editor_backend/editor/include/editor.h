#pragma once

#include "app.h"
#include "camera.h"
#include "graphics_data.h"
#include "physics.h"
#include "scalars_math.h"
#include "transform.h"

#include <vector>
#include <memory>
#include "tracable_tracer.h"
#include "usd_reader.h"
#include "user_input.h"

#include "widget_selector.h"
#include "widget_tracer.h"

class EditorWindow;

class Editor {

public:
    Editor(Application* app, EditorWindow* editorWindow);

    void update(UserInput* input, Camera* camera, GraphicsData* editorData, GraphicsData* debugData = nullptr);

    void castRay(ray r);
    
    template<typename Widget>
    Transform* AddTransform(float3 position){

        auto transform = std::make_unique<Transform>();
        transform->setPosition(position);

        transform->addWidget<Widget>(2);

        transforms.push_back(std::move(transform));    

        return transforms.back().get();
    }

private:
    void updatePrecedence(Transform* transform, UserInput* input);

private:
    std::vector<std::unique_ptr<Transform>> transforms;
    WidgetSelector selector;

    std::unique_ptr<WidgetTracer> widgetTracer;
    std::unique_ptr<TracableTracer> tracer;

    std::unique_ptr<Selection> transformSelectionLogic;
    std::unique_ptr<Selection> widgetSelectionLogic;

    bool showWidgetBoundingBoxes = false;

    Physics* physics;
    EditorWindow* editorWindow;

    Application* app;

    bool drawFemWidgets = true;

    USDReader reader;

    
};