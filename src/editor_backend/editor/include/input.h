#pragma once

#include "scalars_math.h"
#include <GLFW/glfw3.h>

#include <string>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>

class Input {
public:
    Input()
    {
        initializeKeyMap();
    }

    void addKey(const std::string& name)
    {
        const int key = getKeyCode(name);

        if (key == GLFW_KEY_UNKNOWN)
            return;

        trackedKeys.insert(key);
        keyDown[key] = false;
        previousKeyDown[key] = false;
    }

    void update(GLFWwindow* window, float deltaTime)
    {
        previousLeftMouseDown = leftMouseDown;
        previousRightMouseDown = rightMouseDown;
        previousMiddleMouseDown = middleMouseDown;

        previousLeftMouseDown = leftMouseDown;
        previousRightMouseDown = rightMouseDown;

        for (int key : trackedKeys)
        {
            previousKeyDown[key] = keyDown[key];
        }

        this->deltaTime = deltaTime;

        scrollingX = scrollDeltaX - previousScrollDeltaX;
        scrollingY = scrollDeltaY - previousScrollDeltaY;

        previousScrollDeltaX = scrollDeltaX;
        previousScrollDeltaY = scrollDeltaY;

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

        middleMouseDown =
            glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;

        leftMousePressed =
            leftMouseDown && !previousLeftMouseDown;

        leftMouseReleased =
            !leftMouseDown && previousLeftMouseDown;

        rightMousePressed =
            rightMouseDown && !previousRightMouseDown;

        rightMouseReleased =
            !rightMouseDown && previousRightMouseDown;

        middleMousePressed =
            middleMouseDown && !previousMiddleMouseDown;

        middleMouseReleased =
            !middleMouseDown && previousMiddleMouseDown;

        mouseDelta = rawMousePosition - previousRawMousePosition;
        previousRawMousePosition = rawMousePosition;

        if(rightMousePressed){
            rightMouseMovedSincePressed = false;
            lastRightPress = rawMousePosition;
        }

        if(leftMousePressed){
            rightMouseMovedSincePressed = false;
            lastLeftPress = rawMousePosition;
        }

        leftMouseMovedSincePressed = !float3::ApproxEquals(rawMousePosition, lastLeftPress);
        rightMouseMovedSincePressed = !float3::ApproxEquals(rawMousePosition, lastRightPress);

        for (int key : trackedKeys)
        {
            keyDown[key] = glfwGetKey(window, key) == GLFW_PRESS;
        }
    }

    bool isDown(const std::string& name) const
    {
        const int key = getKeyCode(name);

        if (!isTracked(key))
            return false;

        return keyDown.at(key);
    }

    bool isPressed(const std::string& name) const
    {
        const int key = getKeyCode(name);

        if (!isTracked(key))
            return false;

        return keyDown.at(key) && !previousKeyDown.at(key);
    }

    bool isReleased(const std::string& name) const
    {
        const int key = getKeyCode(name);

        if (!isTracked(key))
            return false;

        return !keyDown.at(key) && previousKeyDown.at(key);
    }

public:
    bool leftMouseDown = false;
    bool rightMouseDown = false;

    bool leftMousePressed = false;
    bool leftMouseReleased = false;

    bool rightMousePressed = false;
    bool rightMouseReleased = false;

    bool rightMouseMovedSincePressed = false;
    bool leftMouseMovedSincePressed = false;

    float3 rawMousePosition = float3(0);
    float3 mousePosition = float3(0);
    float3 mouseDelta = float3(0);
    float3 windowSize = float3(0);

    float scrollDeltaY = 0.0f;
    float scrollDeltaX = 0.0f;

    bool middleMouseDown = false;
    bool middleMousePressed = false;
    bool middleMouseReleased = false;

    float scrollingY = 0.0f;
    float scrollingX = 0.0f;

    ray mouseRay = ray::NullRay();

    float deltaTime = 0.0f;

private:
    float3 lastRightPress;
    float3 lastLeftPress;

    bool previousMiddleMouseDown = false;
    float previousScrollDeltaY = 0.0f;
    float previousScrollDeltaX = 0.0f;

    bool previousLeftMouseDown = false;
    bool previousRightMouseDown = false;

    float3 previousRawMousePosition = float3(0);

    std::unordered_set<int> trackedKeys;
    std::unordered_map<int, bool> keyDown;
    std::unordered_map<int, bool> previousKeyDown;

    std::unordered_map<std::string, int> keyMap;

private:
    bool isTracked(int key) const
    {
        return key != GLFW_KEY_UNKNOWN &&
               trackedKeys.find(key) != trackedKeys.end();
    }

    int getKeyCode(std::string name) const
    {
        std::transform(
            name.begin(),
            name.end(),
            name.begin(),
            [](unsigned char c)
            {
                return static_cast<char>(std::tolower(c));
            }
        );

        const auto it = keyMap.find(name);

        if (it == keyMap.end())
            return GLFW_KEY_UNKNOWN;

        return it->second;
    }

    void initializeKeyMap()
    {
        for (char c = 'a'; c <= 'z'; c++)
        {
            std::string keyName(1, c);
            keyMap[keyName] = GLFW_KEY_A + (c - 'a');
        }

        for (char c = '0'; c <= '9'; c++)
        {
            std::string keyName(1, c);
            keyMap[keyName] = GLFW_KEY_0 + (c - '0');
        }

        keyMap["space"] = GLFW_KEY_SPACE;
        keyMap["escape"] = GLFW_KEY_ESCAPE;
        keyMap["esc"] = GLFW_KEY_ESCAPE;
        keyMap["enter"] = GLFW_KEY_ENTER;
        keyMap["return"] = GLFW_KEY_ENTER;
        keyMap["tab"] = GLFW_KEY_TAB;
        keyMap["backspace"] = GLFW_KEY_BACKSPACE;
        keyMap["delete"] = GLFW_KEY_DELETE;

        keyMap["left"] = GLFW_KEY_LEFT;
        keyMap["right"] = GLFW_KEY_RIGHT;
        keyMap["up"] = GLFW_KEY_UP;
        keyMap["down"] = GLFW_KEY_DOWN;

        keyMap["left_shift"] = GLFW_KEY_LEFT_SHIFT;
        keyMap["right_shift"] = GLFW_KEY_RIGHT_SHIFT;
        keyMap["shift"] = GLFW_KEY_LEFT_SHIFT;

        keyMap["left_ctrl"] = GLFW_KEY_LEFT_CONTROL;
        keyMap["right_ctrl"] = GLFW_KEY_RIGHT_CONTROL;
        keyMap["ctrl"] = GLFW_KEY_LEFT_CONTROL;
        keyMap["control"] = GLFW_KEY_LEFT_CONTROL;

        keyMap["left_alt"] = GLFW_KEY_LEFT_ALT;
        keyMap["right_alt"] = GLFW_KEY_RIGHT_ALT;
        keyMap["alt"] = GLFW_KEY_LEFT_ALT;
    }
};