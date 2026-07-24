#pragma once

#include "app.h"
#include "camera.h"
#include "physics.h"
#include "scalars_math.h"
#include "transform.h"

#include <vector>
#include <memory>
#include "user_input.h"

#include "widget_selector.h"

class EditorWindow;

class Editor {

public:
    Editor(Application* app, EditorWindow* editorWindow);

    GraphicsData getDrawData(UserInput* input);
    void update(UserInput* input, Camera* camera);
    void update2D(UserInput* input, Camera* camera);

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