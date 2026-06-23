#pragma once

#include "camera.h"
#include "circle_renderer.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "opengl_window.h"

#include "editor.h"
#include "input.h"

#include <vector>

class EditorWindow : public OpenGLWindow {

public:
    EditorWindow(
    int width = 1200,
    int height = 980,
    const std::string& title = "EditorWindow"
    ) : OpenGLWindow(
        width,
        height,
        title
    ) {
        camera.resize(width, height);
    }

    void onTerminate() override;
    void onUpdate(float deltaTime) override;
    void onRender() override;
    void onCameraChange() override;

private:
    std::vector<InterfaceRenderer*> getRenderers();
    Input& updateInput(float deltaTime);

private:
    Editor editor;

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