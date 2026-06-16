#include "app.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <iostream>
#include <memory>

#include <chrono>
#include <thread>

#include "menu_window.h"
#include "editor_window.h"

Application::Application() {
    glfwSetErrorCallback(Application::glfwErrorCallback);

    startup = glfwInit();

    if (!startup) {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    //appWindows.push_back(std::make_unique<MenuWindow>());
}

Application::~Application()
{
    for (auto& window : appWindows)
    {
        if (window)
        {
            window->terminate();
        }
    }

    appWindows.clear();

    if (startup)
    {
        glfwTerminate();
    }
}

void Application::run()
{
    if (!startup)
    {
        std::cerr << "Cannot run application, startup failed" << std::endl;
        return;
    }

    appWindows.push_back(std::make_unique<EditorWindow>());

    constexpr double targetFPS = 60.0;
    constexpr double targetFrameTime = 1.0 / targetFPS;

    double lastFrameTime = glfwGetTime();

    double debugTimer = glfwGetTime();
    int frameCount = 0;

    while (!appWindows.empty())
    {
        const double frameStart = glfwGetTime();

        glfwPollEvents();

        const double deltaTime = frameStart - lastFrameTime;
        lastFrameTime = frameStart;

        for (auto it = appWindows.begin(); it != appWindows.end(); )
        {
            Window& window = **it;

            if (window.shouldTerminate())
            {
                window.terminate();
                it = appWindows.erase(it);
                continue;
            }

            window.update(deltaTime);

            if (window.shouldTerminate())
            {
                window.terminate();
                it = appWindows.erase(it);
                continue;
            }

            if (window.canRender())
            {
                window.render();
            }

            ++it;
        }

        const double workEnd = glfwGetTime();
        const double workDuration = workEnd - frameStart;
        const double remainingTime = targetFrameTime - workDuration;

        if (remainingTime > 0.0)
        {
            std::this_thread::sleep_for(
                std::chrono::duration<double>(remainingTime)
            );
        }

        frameCount++;

        const double now = glfwGetTime();
        const double debugElapsed = now - debugTimer;

        if (debugElapsed >= 1.0)
        {
            const double fps = static_cast<double>(frameCount) / debugElapsed;

            std::cout
                << "Running"
                << " | Windows: " << appWindows.size()
                << " | FPS: " << static_cast<int>(fps)
                << std::endl;

            frameCount = 0;
            debugTimer = now;
        }
    }
}

void Application::openWindow(std::unique_ptr<Window> window) {
    appWindows.push_back(std::move(window));
}

void Application::glfwErrorCallback(
    int error,
    const char* description
) {
    std::cerr << "GLFW Error "
              << error
              << ": "
              << description
              << '\n';
}