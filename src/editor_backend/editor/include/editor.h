#pragma once

#include "app.h"
#include "camera.h"
#include "physics.h"
#include "scalars_math.h"
#include "transform.h"

#include <vector>
#include <memory>
#include "input.h"

#include "widget_selector.h"

class EditorWindow;

class Editor {

public:
    Editor(Application* app, EditorWindow* editorWindow);

    GraphicsData getDrawData(Input& input);
    void update(Input& input, Camera* camera);
    void update2D(Input& input, Camera* camera);

    void castRay(ray r);
    
    Transform* AddTransform(float3 position);

private:
    std::vector<std::unique_ptr<Transform>> transforms;
    WidgetSelector selector;

    bool showWidgetBoundingBoxes = false;

    Physics* physics;
    EditorWindow* editorWindow;

    Application* app;
};