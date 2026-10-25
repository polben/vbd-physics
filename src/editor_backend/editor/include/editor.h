#pragma once

#include "app.h"
#include "camera.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "scene.h"
#include "transform.h"

#include <vector>
#include <memory>
#include "tracable_tracer.h"
#include "user_input.h"

#include "widget_selector.h"
#include "widget_tracer.h"

class EditorWindow;

class Editor {

public:
    std::string sceneName = "/home/ben/scenes/scene_polygons.usdc";
    //std::string sceneName = "/home/ben/scenes/scene_objects.usdc";
    //std::string sceneName = "/home/ben/scenes/duck.usdc";
    //std::string sceneName = "/home/ben/scenes/banana.usdc";
    //std::string sceneName = "/home/ben/scenes/anvil.usdc";
    //std::string sceneName = "/home/ben/scenes/golfball.usdc";

    std::string mshName = "/home/ben/IPC-main/input/tetMeshes/alien.msh";

    Editor(Application* app, EditorWindow* editorWindow);

    void update(UserInput* input, Camera* camera, GraphicsData* editorData, GraphicsData* debugData = nullptr);

    void castRay(ray r);
    
    Transform* AddTransform(float3 position){

        auto transform = std::make_unique<Transform>();
        transform->setPosition(position);


        transforms.push_back(std::move(transform));    

        return transforms.back().get();
    }

    Scene* GetScene(){
        return scene.get();
    }
    
private:
    void updatePrecedence(Transform* transform, UserInput* input);

    void loadScene(std::string filePath);
    void loadSceneToPhysics();

private:
    std::vector<std::unique_ptr<Transform>> transforms;
    WidgetSelector selector;

    std::unique_ptr<WidgetTracer> widgetTracer;
    std::unique_ptr<TracableTracer> tracer;

    std::unique_ptr<Selection> transformSelectionLogic;
    std::unique_ptr<Selection> widgetSelectionLogic;

    bool showWidgetBoundingBoxes = false;

    EditorWindow* editorWindow;

    Application* app;

    bool drawFemWidgets = true;


    std::unique_ptr<Scene> scene;

};