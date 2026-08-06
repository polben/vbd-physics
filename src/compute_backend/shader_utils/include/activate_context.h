#pragma once

#include <GLFW/glfw3.h>

class OpenglContext;

class ActivateContext {
public:
    explicit ActivateContext(OpenglContext* contextToActivate);
    ~ActivateContext();

    ActivateContext(const ActivateContext&) = delete;
    ActivateContext& operator=(const ActivateContext&) = delete;

private:
    GLFWwindow* previousContext;
};