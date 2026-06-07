#pragma once

#include "float3_renderer.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include <string>

#include "camera.h"

class RenderWindow
{
public:
    RenderWindow(
        int width,
        int height,
        const std::string& title,
        Float3Renderer& renderer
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

    Float3Renderer& m_renderer;

    bool m_rendererInitialized = false;
    bool m_destroyed = false;

    static int s_glfwWindowCount;

    
    float moveSpeed = 2.5f;
    float mouseSens = 1.0f;

    double m_lastMouseX = 0.0;
    double m_lastMouseY = 0.0;
    bool m_firstMouse = true;
};