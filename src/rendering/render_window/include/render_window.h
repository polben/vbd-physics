#pragma once

#include "interface_renderer.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include <string>

#include "camera.h"
#include "interface_renderer.h"

class RenderWindow
{
public:
    RenderWindow(
        int width,
        int height,
        const std::string& title,
        InterfaceRenderer& iRenderer
    );

    ~RenderWindow();

    bool create();
    void run();
    void close();

    GLFWwindow* window() const
    {
        return m_window;
    }

    int width() const
    {
        return m_width;
    }

    int height() const
    {
        return m_height;
    }

    Camera camera;


private:
    void beginFrame();
    void destroy();

private:
    static void glfwErrorCallback(
        int error,
        const char* description
    );

    static void framebufferSizeCallback(
        GLFWwindow* window,
        int width,
        int height
    );

    void updateCameraInput(float deltaTime);

private:
    int m_width = 0;
    int m_height = 0;
    std::string m_title;

    GLFWwindow* m_window = nullptr;

    InterfaceRenderer& iRenderer;

    bool m_rendererInitialized = false;
    bool m_destroyed = false;

    static int s_glfwWindowCount;

    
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