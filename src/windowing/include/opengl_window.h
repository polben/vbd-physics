#pragma once

#include <string>
#include <vector>

#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include "camera.h"
#include "input.h"
#include "interface_renderer.h"

#include "window.h"

class OpenGLWindow : public Window
{
public:
    OpenGLWindow(
        int width = 1200,
        int height = 980,
        const std::string& title = "OpenGLWindow"
    );

    ~OpenGLWindow();

    OpenGLWindow(const OpenGLWindow&) = delete;
    OpenGLWindow& operator=(const OpenGLWindow&) = delete;

protected:
    void render(
        const std::vector<InterfaceRenderer*>& renderers,
        Camera& camera
    );

    Input input;
};