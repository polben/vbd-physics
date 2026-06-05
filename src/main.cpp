#include "render_window.h"

#include <cmath>
#include <iostream>

class SimpleRenderWindow : public RenderWindow
{
public:
    SimpleRenderWindow()
        : RenderWindow(1280, 720, "Barebones OpenGL Render Window")
    {
    }

protected:
    void on_create() override
    {
        std::cout << "Window created\n";
    }

    void on_update(float delta_time) override
    {
        // Close when Escape is pressed
        if (glfwGetKey(window(), GLFW_KEY_ESCAPE) == GLFW_PRESS)
        {
            close();
        }

        m_time += delta_time;
    }

    void on_render() override
    {
        float r = 0.1f;
        float g = 0.12f + 0.25f * static_cast<float>((std::sin(m_time) + 1.0f) * 0.5f);
        float b = 0.15f;
        float a = 1.0f;

        glClearColor(r, g, b, a);
        glClear(GL_COLOR_BUFFER_BIT);
    }

    void on_destroy() override
    {
        std::cout << "Window destroyed\n";
    }

private:
    float m_time = 0.0f;
};

int main()
{
    SimpleRenderWindow window;

    if (!window.create())
    {
        return 1;
    }

    window.run();

    return 0;
}