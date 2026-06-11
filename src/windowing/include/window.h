#pragma once

#include <string>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <vector>
#include "interface_renderer.h"

class Window{

public:
    Window(
        int width = 640,
        int height = 480,
        const std::string& title = "GLFW Window"
    );
    virtual ~Window();


    virtual void onTerminate() = 0;
    virtual void onUpdate(float deltaTime) = 0;
    virtual void onRender() = 0;
    virtual void onCameraChange() = 0;


    bool shouldTerminate();
    void setTerminate();
    void terminate();
    void update(float deltaTime);
    void render();
    bool canRender();

protected:
    GLFWwindow* getWindowPointer();
    int getWidth() { return width; }
    int getHeight() { return height; }

private:
    static void framebufferSizeCallback(
        GLFWwindow* window,
        int width,
        int height
    );

private:
    int width;
    int height;
    std::string title;
    bool terminateFlag;
    bool initialized = false;

    GLFWwindow* window = nullptr;
};