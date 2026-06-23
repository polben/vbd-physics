#pragma once

#include "scalars_math.h"
#include <GLFW/glfw3.h>

class Input {
public:
    void update(GLFWwindow* window, float deltaTime)
    {
        previousLeftMouseDown = leftMouseDown;
        previousRightMouseDown = rightMouseDown;

        this->deltaTime = deltaTime;

        double cursorX = 0.0;
        double cursorY = 0.0;
        glfwGetCursorPos(window, &cursorX, &cursorY);

        rawMousePosition = float3(
            static_cast<float>(cursorX),
            static_cast<float>(cursorY),
            0.0f
        );

        int windowWidth = 0;
        int windowHeight = 0;
        glfwGetWindowSize(window, &windowWidth, &windowHeight);

        int framebufferWidth = 0;
        int framebufferHeight = 0;
        glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);

        const float scaleX =
            windowWidth > 0
                ? static_cast<float>(framebufferWidth) / static_cast<float>(windowWidth)
                : 1.0f;

        const float scaleY =
            windowHeight > 0
                ? static_cast<float>(framebufferHeight) / static_cast<float>(windowHeight)
                : 1.0f;

        mousePosition = float3(
            static_cast<float>(cursorX) * scaleX,
            static_cast<float>(cursorY) * scaleY,
            0.0f
        );

        windowSize = float3(
            static_cast<float>(framebufferWidth),
            static_cast<float>(framebufferHeight),
            0.0f
        );

        leftMouseDown =
            glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;

        rightMouseDown =
            glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;

        leftMousePressed =
            leftMouseDown && !previousLeftMouseDown;

        leftMouseReleased =
            !leftMouseDown && previousLeftMouseDown;

        rightMousePressed =
            rightMouseDown && !previousRightMouseDown;

        rightMouseReleased =
            !rightMouseDown && previousRightMouseDown;

        mouseDelta = rawMousePosition - previousRawMousePosition;

        previousRawMousePosition = rawMousePosition;
    }

public:
    bool leftMouseDown = false;
    bool rightMouseDown = false;

    bool leftMousePressed = false;
    bool leftMouseReleased = false;

    bool rightMousePressed = false;
    bool rightMouseReleased = false;

    float3 rawMousePosition = float3(0);
    float3 mousePosition = float3(0);
    float3 mouseDelta = float3(0);
    float3 windowSize = float3(0);

    ray mouseRay = ray::NullRay();

    float deltaTime = 0.0f;

private:
    bool previousLeftMouseDown = false;
    bool previousRightMouseDown = false;

    float3 previousRawMousePosition = float3(0);
};