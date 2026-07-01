#pragma once

#include "camera.h"
#include "circle_renderer.h"
#include "compute_backend.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "window.h"

#include "input.h"

#include <GLFW/glfw3.h>
#include <vector>

class SimulationWindow : public Window {

public:
    SimulationWindow(
    int width = 1200,
    int height = 980,
    const std::string& title = "SimulationWindow"
    ) : Window(width, height, title), gridRenderer(this), lineRenderer(this), circleRenderer(this) {
        camera.resize(width, height);
    }

    int onUpdate(float deltaTime) override;

    /*~SimulationWindow(){
        std::cout << "sim window destructor" << std::endl;
    }*/


private:
    std::vector<InterfaceRenderer*> get3DRenderers() override;
    Camera* getCamera() override;
    Input& updateInput(float deltaTime);

private:
    ComputeBackend computeBackend;

    Camera camera;
    GridRenderer gridRenderer;
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;

private:
    float moveSpeed = 2.5f;
    float mouseSens = 1.0f;

    // Cinematic camera mode
    float cinematicMouseSens = 0.25f;
    float cinematicSmoothing = 12.0f;

    float m_smoothedMouseXDelta = 0.0f;
    float m_smoothedMouseYDelta = 0.0f;

    double m_lastMouseX = 0.0;
    double m_lastMouseY = 0.0;
    bool m_firstMouse = true;
};