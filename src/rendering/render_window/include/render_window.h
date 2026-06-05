#pragma once

#include <string>

// must include glad before glfw
#include <glad/gl.h>

#include <GLFW/glfw3.h>

class RenderWindow
{
public:
    RenderWindow(
        int width,
        int height,
        const std::string& title
    );

    virtual ~RenderWindow();

    RenderWindow(const RenderWindow&) = delete;
    RenderWindow& operator=(const RenderWindow&) = delete;

    bool create();
    void run();

protected:
    virtual void on_create() {}
    virtual void on_update(float delta_time) {}
    virtual void on_render() = 0;
    virtual void on_destroy() {}

    void close();

    GLFWwindow* window() const { return m_window; }

    int width() const { return m_width; }
    int height() const { return m_height; }

private:
    static void glfw_error_callback(int error, const char* description);
    static void framebuffer_size_callback(GLFWwindow* window, int width, int height);

private:
    int m_width;
    int m_height;
    std::string m_title;

    GLFWwindow* m_window = nullptr;

    static int s_glfw_window_count;
};