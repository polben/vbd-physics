#include "window.h"

#include "activate_context.h"
#include "camera.h"
#include "interface_renderer.h"
#include <iostream>
#include "opengl_context.h"
#include <GLFW/glfw3.h>
#include <vector>

Window::Window(
    Application* app,
    int width,
    int height,
    const std::string& title
) : OpenglContext(app),
    width(width),
    height(height),
    title(title)

{
    ActivateContext ctx(this);

    GLFWwindow* context = getContext();

    glfwSetWindowTitle(context, title.c_str());
    glfwShowWindow(context);
    glfwSetWindowSize(context, width, height);

    
    glfwMakeContextCurrent(context);
    glfwSwapInterval(0);

    if (!gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress)))
    {
        std::cerr << "Failed to initialize GLAD for window\n";
        return;
    }

    glfwSetWindowUserPointer(context, this);


    glfwSetFramebufferSizeCallback(
        context,
        Window::windowSizeChange
    );

    glfwSetScrollCallback(context, scrollCallback);


    int framebufferWidth = 0;
    int framebufferHeight = 0;

    glfwGetFramebufferSize(
        context,
        &framebufferWidth,
        &framebufferHeight
    );

    this->width = framebufferWidth;
    this->height = framebufferHeight;

    glViewport(0, 0, this->width, this->height);

    glEnable(GL_DEPTH_TEST);
    glLineWidth(1.0f);


    // set keys to query
    Input& input = getInput();
    input.addKey("w");
    input.addKey("a");
    input.addKey("s");
    input.addKey("d");

    return;
}

// final override, context is opengl context
int Window::contextUpdate(float deltaTime) {
    if(glfwWindowShouldClose(getContext())){
        setTerminate();
        return 0;
    }

    input.update(getContext(), deltaTime);

    onUpdate(deltaTime);

    glViewport(0, 0, width, height);

    glClearColor(0.1f, 0.1f, 0.15f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    std::vector<InterfaceRenderer* > renderers = get3DRenderers();
    Camera* camera = getCamera();

    if(!renderers.empty() && camera != nullptr){
        camera->updateFromInput(getInput());


        for (InterfaceRenderer* renderer : get3DRenderers())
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

            if (!renderer->render(*getCamera()))
            {
                std::cerr << "Renderer render failed\n";
            }
        }
    }

    onRender2D();

    glfwSwapBuffers(getContext());

    return 0;
}

void Window::windowSizeChange(
    GLFWwindow* glfwWindow,
    int width,
    int height
)
{
    Window* renderWindow =
        static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow));

    if (!renderWindow)      
    {
        return;
    }

    renderWindow->width = width;
    renderWindow->height = height;

    if (width <= 0 || height <= 0)
    {
        return;
    }

    GLFWwindow* previousContext = glfwGetCurrentContext();

    glfwMakeContextCurrent(glfwWindow);

    renderWindow->onWindowSizeChange();

    glViewport(0, 0, width, height);

    glfwMakeContextCurrent(previousContext);
}

void Window::onWindowSizeChange()
{
    Camera* camera = getCamera();

    if(camera != nullptr){
        GLFWwindow* window = getContext();

        int framebufferWidth = 0;
        int framebufferHeight = 0;

        glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);

        getCamera()->resize(framebufferWidth, framebufferHeight);
    }
}

void Window::scrollCallback(GLFWwindow* window, double xOffset, double yOffset)
{
    Window* win =
        static_cast<Window*>(glfwGetWindowUserPointer(window));

    if (win == nullptr)
    {
        return;
    }

    win->getInput().scrollDeltaX += static_cast<float>(xOffset);
    win->getInput().scrollDeltaY += static_cast<float>(yOffset);
}