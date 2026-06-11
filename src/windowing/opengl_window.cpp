#include "opengl_window.h"
#include "window.h"

#include <GLFW/glfw3.h>
#include <iostream>


OpenGLWindow::OpenGLWindow(
    int width,
    int height,
    const std::string& title
) :
Window(
    width,
    height,
    title)
{
}

OpenGLWindow::~OpenGLWindow()
{
}

void OpenGLWindow::render(
    const std::vector<InterfaceRenderer*>& renderers,
    Camera& camera
)
{

    for (InterfaceRenderer* renderer : renderers)
    {
        if (renderer == nullptr)
        {
            continue;
        }

        if (!renderer->isInited())
        {
            if (!renderer->init())
            {
                std::cerr << "Renderer initialization failed\n";
                continue;
            }
        }

        if (!renderer->render(camera))
        {
            std::cerr << "Renderer render failed\n";
        }
    }

}

