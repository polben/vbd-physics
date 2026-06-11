#include "window.h"

#include "iostream"
#include <GLFW/glfw3.h>

Window::Window(
    int width,
    int height,
    const std::string& title
) :
    width(width),
    height(height),
    title(title),
    terminateFlag(false),
    initialized(false)
{
    window = glfwCreateWindow(
        width,
        height,
        title.c_str(),
        nullptr,
        nullptr
    );

    if(!window){
        std::cerr << "Failed to create a GLFW window" << std::endl;
        initialized = false;
        return;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(0);

    if (!gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress)))
    {
        std::cerr << "Failed to initialize GLAD for window\n";
        initialized = false;
        return;
    }

    glfwSetWindowUserPointer(window, this);

    glfwSetFramebufferSizeCallback(
        window,
        Window::framebufferSizeCallback
    );

    int framebufferWidth = 0;
    int framebufferHeight = 0;

    glfwGetFramebufferSize(
        window,
        &framebufferWidth,
        &framebufferHeight
    );

    this->width = framebufferWidth;
    this->height = framebufferHeight;

    glViewport(0, 0, this->width, this->height);

    glEnable(GL_DEPTH_TEST);
    glLineWidth(1.0f);

    initialized = true;
}

Window::~Window()
{
    if (window)
    {
        glfwDestroyWindow(window);
        window = nullptr;
    }
}

void Window::update(float deltaTime)
{
    if (!initialized)
    {
        std::cerr << "Window is not initialized" << std::endl;
        return;
    }

    if (glfwWindowShouldClose(window))
    {
        setTerminate();
        return;
    }

    glfwMakeContextCurrent(window);

    onUpdate(deltaTime);

}

bool Window::canRender()
{
    if (!initialized || !window)
    {
        return false;
    }

    if (glfwWindowShouldClose(window))
    {
        return false;
    }

    if (glfwGetWindowAttrib(window, GLFW_ICONIFIED))
    {
        return false;
    }


    if (width <= 0 || height <= 0)
    {
        return false;
    }

    return true;
}

void Window::render()
{

    glfwMakeContextCurrent(window);

    glViewport(0, 0, width, height);

    glClearColor(0.1f, 0.1f, 0.15f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    onRender();

    glfwSwapBuffers(window);
}

void Window::terminate()
{
    if (!window)
    {
        return;
    }

    initialized = false;

    onTerminate();

    glfwDestroyWindow(window);
    window = nullptr;
}

bool Window::shouldTerminate(){
    return terminateFlag;
}

void Window::setTerminate(){
    terminateFlag = true;
}

void Window::framebufferSizeCallback(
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

    renderWindow->onCameraChange();

    glfwMakeContextCurrent(glfwWindow);
    glViewport(0, 0, width, height);
}

GLFWwindow* Window::getWindowPointer(){
    return window;
}
