#pragma once

#include "app.h"
#include "camera.h"
#include "graphics_data.h"
#include "physics.h"
#include "scalars_math.h"
#include "transform.h"

#include <vector>
#include <memory>
#include "transform_tracer.h"
#include "user_input.h"

#include "widget_selector.h"
#include "widget_tracer.h"

class EditorWindow;

class Editor {

public:
    Editor(Application* app, EditorWindow* editorWindow);

    GraphicsData getDrawData(UserInput* input);
    void update(UserInput* input, Camera* camera, GraphicsData* debugData = nullptr);

    void castRay(ray r);
    
    Transform* AddTransform(float3 position);

private:
    std::vector<std::unique_ptr<Transform>> transforms;
    WidgetSelector selector;

    std::unique_ptr<WidgetTracer> widgetTracer;
    std::unique_ptr<TransformTracer> transformTracer;

    std::unique_ptr<Selection> transformSelectionLogic;

    bool showWidgetBoundingBoxes = false;

    Physics* physics;
    EditorWindow* editorWindow;

    Application* app;
};