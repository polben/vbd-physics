#pragma once

#include "scalars_math.h"
#include <GLFW/glfw3.h>

#include <string>
#include <unordered_map>
#include <unordered_set>

class Window;

class UserInput {
public:
    UserInput(Window* window);

    void addKey(const std::string& name);

    void update(float deltaTime);

    bool isDown(const std::string& name) const;

    bool isPressed(const std::string& name) const;

    bool isReleased(const std::string& name) const;

public:
    bool leftMouseDown = false;
    bool rightMouseDown = false;

    bool leftMousePressed = false;
    bool leftMouseReleased = false;

    bool rightMousePressed = false;
    bool rightMouseReleased = false;

    bool rightMouseMovedSincePressed = false;
    bool leftMouseMovedSincePressed = false;

    bool scrolledUp = false;
    bool scrolledDown = false;
    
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

    Window* window;
private:
    bool isTracked(int key) const;

    int getKeyCode(std::string name) const;

    void initializeKeyMap();
};