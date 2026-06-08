#include "render_window.h"
#include "camera.h"
#include "interface_renderer.h"

#include <iostream>

int RenderWindow::s_glfwWindowCount = 0;

RenderWindow::RenderWindow(
    int width,
    int height,
    const std::string& title,
    InterfaceRenderer& iRenderer
)
    : m_width(width),
      m_height(height),
      m_title(title),
      iRenderer(iRenderer),
      camera(Camera::CameraConfig{
        width,
          height,
          1.0f,
          0.1f,
          100.0f
      })
{
}

RenderWindow::~RenderWindow()
{
    destroy();
}

bool RenderWindow::create()
{
    if (s_glfwWindowCount == 0)
    {
        glfwSetErrorCallback(RenderWindow::glfwErrorCallback);

        if (!glfwInit())
        {
            std::cerr << "Failed to initialize GLFW\n";
            return false;
        }
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

    m_window = glfwCreateWindow(
        m_width,
        m_height,
        m_title.c_str(),
        nullptr,
        nullptr
    );

    if (!m_window)
    {
        std::cerr << "Failed to create GLFW window\n";

        if (s_glfwWindowCount == 0)
        {
            glfwTerminate();
        }

        return false;
    }

    s_glfwWindowCount++;

    glfwMakeContextCurrent(m_window);
    glfwSwapInterval(1);

    if (!gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress)))
    {
        std::cerr << "Failed to initialize GLAD\n";
        destroy();
        return false;
    }

    std::cout << "OpenGL version: "
              << glGetString(GL_VERSION)
              << '\n';

    std::cout << "GLSL version: "
              << glGetString(GL_SHADING_LANGUAGE_VERSION)
              << '\n';

    std::cout << "GPU: "
              << glGetString(GL_RENDERER)
              << '\n';

    glfwSetWindowUserPointer(m_window, this);


    glfwSetFramebufferSizeCallback(
        m_window,
        RenderWindow::framebufferSizeCallback
    );

    int framebufferWidth = 0;
    int framebufferHeight = 0;

    glfwGetFramebufferSize(
        m_window,
        &framebufferWidth,
        &framebufferHeight
    );

    m_width = framebufferWidth;
    m_height = framebufferHeight;

    camera.resize(m_width, m_height);

    glViewport(0, 0, m_width, m_height);

    glEnable(GL_DEPTH_TEST);
    glLineWidth(1.0f);

    if (!iRenderer.init())
    {
        std::cerr << "Failed to initialize renderer\n";
        destroy();
        return false;
    }

    m_rendererInitialized = true;

    return true;
}

void RenderWindow::run()
{
    if (!m_window)
    {
        std::cerr << "RenderWindow::run() called before create()\n";
        return;
    }

    double lastTime = glfwGetTime();

    while (!glfwWindowShouldClose(m_window))
    {
        const double currentTime = glfwGetTime();
        const float deltaTime = static_cast<float>(currentTime - lastTime);
        lastTime = currentTime;

        glfwPollEvents();

        if (glfwGetKey(m_window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        {
            close();
        }

        updateCameraInput(deltaTime);

        beginFrame();

        if (!iRenderer.render(this->camera))
        {
            std::cerr << "Renderer failed to render frame\n";
        }

        glfwSwapBuffers(m_window);
    }
}

void RenderWindow::updateCameraInput(float deltaTime)
{
    const bool rightMouseDown =
        glfwGetMouseButton(m_window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;

    const bool cinematicMode = true;
        //glfwGetKey(m_window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS;

    double mouseX = 0.0;
    double mouseY = 0.0;
    glfwGetCursorPos(m_window, &mouseX, &mouseY);

    if (!rightMouseDown)
    {
        m_lastMouseX = mouseX;
        m_lastMouseY = mouseY;
        m_firstMouse = true;

        m_smoothedMouseXDelta = 0.0f;
        m_smoothedMouseYDelta = 0.0f;

        return;
    }

    if (m_firstMouse)
    {
        m_lastMouseX = mouseX;
        m_lastMouseY = mouseY;
        m_firstMouse = false;

        m_smoothedMouseXDelta = 0.0f;
        m_smoothedMouseYDelta = 0.0f;
    }

    float forwardDelta = 0.0f;
    float sidewaysDelta = 0.0f;

    const float moveAmount = moveSpeed * deltaTime;

    if (glfwGetKey(m_window, GLFW_KEY_W) == GLFW_PRESS)
    {
        forwardDelta += moveAmount;
    }

    if (glfwGetKey(m_window, GLFW_KEY_S) == GLFW_PRESS)
    {
        forwardDelta -= moveAmount;
    }

    if (glfwGetKey(m_window, GLFW_KEY_D) == GLFW_PRESS)
    {
        sidewaysDelta += moveAmount;
    }

    if (glfwGetKey(m_window, GLFW_KEY_A) == GLFW_PRESS)
    {
        sidewaysDelta -= moveAmount;
    }

    camera.updatePosition(-forwardDelta, sidewaysDelta);

    const float activeMouseSens =
        cinematicMode ? cinematicMouseSens : mouseSens;

    const float rawXDelta =
        static_cast<float>(mouseX - m_lastMouseX) * activeMouseSens;

    const float rawYDelta =
        static_cast<float>(mouseY - m_lastMouseY) * activeMouseSens;

    m_lastMouseX = mouseX;
    m_lastMouseY = mouseY;

    float xDelta = rawXDelta;
    float yDelta = rawYDelta;

    if (cinematicMode)
    {
        // Exponential smoothing factor.
        // Higher cinematicSmoothing = faster response.
        const float t = 1.0f - std::exp(-cinematicSmoothing * deltaTime);

        m_smoothedMouseXDelta +=
            (rawXDelta - m_smoothedMouseXDelta) * t;

        m_smoothedMouseYDelta +=
            (rawYDelta - m_smoothedMouseYDelta) * t;

        xDelta = m_smoothedMouseXDelta;
        yDelta = m_smoothedMouseYDelta;
    }
    else
    {
        // Prevent old cinematic smoothing from affecting normal mode.
        m_smoothedMouseXDelta = rawXDelta;
        m_smoothedMouseYDelta = rawYDelta;
    }

    camera.updateView(-xDelta, -yDelta);
}

void RenderWindow::close()
{
    if (m_window)
    {
        glfwSetWindowShouldClose(m_window, true);
    }
}

void RenderWindow::beginFrame()
{
    glClearColor(0.08f, 0.08f, 0.10f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void RenderWindow::destroy()
{
    if (m_destroyed)
    {
        return;
    }

    m_destroyed = true;

    if (m_window)
    {
        glfwMakeContextCurrent(m_window);

        if (m_rendererInitialized)
        {
            iRenderer.release();
            m_rendererInitialized = false;
        }

        glfwDestroyWindow(m_window);
        m_window = nullptr;

        s_glfwWindowCount--;

        if (s_glfwWindowCount == 0)
        {
            glfwTerminate();
        }
    }
}

void RenderWindow::glfwErrorCallback(
    int error,
    const char* description
)
{
    std::cerr << "GLFW Error "
              << error
              << ": "
              << description
              << '\n';
}

void RenderWindow::framebufferSizeCallback(
    GLFWwindow* window,
    int width,
    int height
)
{
    RenderWindow* renderWindow =
        static_cast<RenderWindow*>(glfwGetWindowUserPointer(window));

    if (!renderWindow)
    {
        return;
    }

    renderWindow->m_width = width;
    renderWindow->m_height = height;

    renderWindow->camera.resize(width, height);

    glViewport(0, 0, width, height);
}