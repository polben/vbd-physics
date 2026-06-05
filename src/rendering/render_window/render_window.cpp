#include "render_window.h"

#include <iostream>

int RenderWindow::s_glfw_window_count = 0;

RenderWindow::RenderWindow(
    int width,
    int height,
    const std::string& title
)
    : m_width(width),
      m_height(height),
      m_title(title)
{
}

RenderWindow::~RenderWindow()
{
    if (m_window)
    {
        on_destroy();

        glfwDestroyWindow(m_window);
        m_window = nullptr;

        s_glfw_window_count--;

        if (s_glfw_window_count == 0)
        {
            glfwTerminate();
        }
    }
}

bool RenderWindow::create()
{
    if (s_glfw_window_count == 0)
    {
        glfwSetErrorCallback(RenderWindow::glfw_error_callback);

        if (!glfwInit())
        {
            std::cerr << "Failed to initialize GLFW\n";
            return false;
        }
    }

    // OpenGL 4.3 Core Profile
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

        if (s_glfw_window_count == 0)
        {
            glfwTerminate();
        }

        return false;
    }

    s_glfw_window_count++;

    glfwMakeContextCurrent(m_window);
glfwSwapInterval(1); // Enable vsync

if (!gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress)))
{
    std::cerr << "Failed to initialize GLAD\n";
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

// Small GLAD test: this requires modern OpenGL function loading.
GLuint test_vao = 0;
glGenVertexArrays(1, &test_vao);

if (test_vao == 0)
{
    std::cerr << "GLAD test failed: glGenVertexArrays returned 0\n";
    return false;
}

std::cout << "GLAD test passed: created VAO "
          << test_vao
          << '\n';

glDeleteVertexArrays(1, &test_vao);

glfwSetWindowUserPointer(m_window, this);

    glfwSetFramebufferSizeCallback(m_window, RenderWindow::framebuffer_size_callback);

    int framebuffer_width = 0;
    int framebuffer_height = 0;
    glfwGetFramebufferSize(m_window, &framebuffer_width, &framebuffer_height);
    glViewport(0, 0, framebuffer_width, framebuffer_height);

    on_create();

    return true;
}

void RenderWindow::run()
{
    if (!m_window)
    {
        std::cerr << "RenderWindow::run() called before create()\n";
        return;
    }

    float last_time = static_cast<float>(glfwGetTime());

    while (!glfwWindowShouldClose(m_window))
    {
        float current_time = static_cast<float>(glfwGetTime());
        float delta_time = current_time - last_time;
        last_time = current_time;

        glfwPollEvents();

        on_update(delta_time);

        on_render();

        glfwSwapBuffers(m_window);
    }
}

void RenderWindow::close()
{
    if (m_window)
    {
        glfwSetWindowShouldClose(m_window, true);
    }
}

void RenderWindow::glfw_error_callback(int error, const char* description)
{
    std::cerr << "GLFW Error " << error << ": " << description << '\n';
}

void RenderWindow::framebuffer_size_callback(GLFWwindow* window, int width, int height)
{
    glViewport(0, 0, width, height);

    RenderWindow* render_window =
        static_cast<RenderWindow*>(glfwGetWindowUserPointer(window));

    if (render_window)
    {
        render_window->m_width = width;
        render_window->m_height = height;
    }
}