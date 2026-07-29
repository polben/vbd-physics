#include "window.h"
#include "camera.h"
#include "user_input.h"

#include <GLFW/glfw3.h>
#include <chrono>

UserInput::UserInput(Window* window)
{
    this->window = window;

    initializeKeyMap();
}



void UserInput::update(float deltaTime)
{
    GLFWwindow* windowPtr = this->window->GetContext();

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
    glfwGetCursorPos(windowPtr, &cursorX, &cursorY);

    rawMousePosition = float3(
        static_cast<float>(cursorX),
        static_cast<float>(cursorY),
        0.0f
    );

    int windowWidth = 0;
    int windowHeight = 0;
    glfwGetWindowSize(windowPtr, &windowWidth, &windowHeight);

    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetFramebufferSize(windowPtr, &framebufferWidth, &framebufferHeight);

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
        glfwGetMouseButton(windowPtr, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;

    rightMouseDown =
        glfwGetMouseButton(windowPtr, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;

    middleMouseDown =
        glfwGetMouseButton(windowPtr, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;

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

    scrolledUp = scrollingY && scrollDeltaY > 0;
    scrolledDown = scrollingY && scrollDeltaY < 0;
    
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

    if(DoubleClicked){
        DoubleClicked = false;
    }
    
    if(leftMouseReleased){
        auto now = std::chrono::steady_clock::now();

        float elapsedSeconds = std::chrono::duration<double>(now - lastLeftClick).count();

        if(elapsedSeconds <= doubleClickSpeed){
            DoubleClicked = true;
        }else{
            DoubleClicked = false;
        }

        lastLeftClick = now;

    }

    if(leftMousePressed){
        lastClickPosition = mousePosition;
    }

    if(leftMouseDown){
        DragVector = mousePosition - lastClickPosition;
    }


    ZeroDrag = float3::ApproxEquals(DragVector, float3::Zero, 4);

    for (int key : trackedKeys)
    {
        keyDown[key] = glfwGetKey(windowPtr, key) == GLFW_PRESS;
    }

    Camera* camera = window->getCamera();
    if(camera){
        mouseRay = camera->screenPointToRay(mousePosition.x, mousePosition.y);
    }
}

bool UserInput::isDown(const std::string& name) const
{
    const int key = getKeyCode(name);

    if (!isTracked(key))
        return false;

    return keyDown.at(key);
}

bool UserInput::isPressed(const std::string& name) const
{
    const int key = getKeyCode(name);

    if (!isTracked(key))
        return false;

    return keyDown.at(key) && !previousKeyDown.at(key);
}

bool UserInput::isReleased(const std::string& name) const
{
    const int key = getKeyCode(name);

    if (!isTracked(key))
        return false;

    return !keyDown.at(key) && previousKeyDown.at(key);
}

void UserInput::addKey(const std::string& name)
{
    const int key = getKeyCode(name);

    if (key == GLFW_KEY_UNKNOWN)
        return;

    trackedKeys.insert(key);
    keyDown[key] = false;
    previousKeyDown[key] = false;
}

bool UserInput::isTracked(int key) const
{
    return key != GLFW_KEY_UNKNOWN &&
            trackedKeys.find(key) != trackedKeys.end();
}

int UserInput::getKeyCode(std::string name) const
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

void UserInput::initializeKeyMap()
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
