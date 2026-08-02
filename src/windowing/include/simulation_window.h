#pragma once

#include "app.h"
#include "circle_renderer.h"
#include "graphics_data.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "physics.h"
#include "scene.h"
#include "simulation_settings.h"
#include "triangle_renderer.h"
#include "window.h"
#include "camera.h"

#include "user_input.h"

#include <GLFW/glfw3.h>
#include <memory>
#include <vector>

class SimulationWindow : public Window {

public:
    float simDelta = 0.01f;
    int subSteps = 3;

    SimulationWindow(
        Application* app,
        int width = 1200,
        int height = 980,
        const std::string& title = "SimulationWindow"
    );

    ~SimulationWindow();
    
    int onUpdate(float deltaTime) override;

    void SetPhysics(Physics* physicsToVisualize){
        this->physicsPointer = physicsToVisualize;
    }


private:
    std::vector<InterfaceRenderer*> get3DRenderers() override;
    Camera* getCamera() override;
    UserInput* updateInput(float deltaTime);

    void WriteMeshesToStage(Physics* physics, Editor* editor);


private:
    Physics* physicsPointer;

    Camera camera;
    GridRenderer gridRenderer;
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;
    TriangleRenderer triangleRenderer;


    bool paused = true;
    bool stageInitialized = false;
};