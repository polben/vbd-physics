#pragma once

#include <string>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <vector>
#include "interface_renderer.h"
#include "opengl_context.h"
#include "editor/input.h"

class Window : public OpenglContext{

public:
    Window(
        int width = 640,
        int height = 480,
        const std::string& title = "GLFW Window"
    );
    

protected:
    int contextUpdate(float deltaTime) override final;
    
    virtual int onUpdate(float deltaTime) = 0;
    virtual void onRender2D() {

    };
    virtual std::vector<InterfaceRenderer*> get3DRenderers() {
        return {};
    };
    virtual Camera* getCamera(){
        return nullptr;
    };

    int getWidth() { return width; }
    int getHeight() { return height; }
    Input& getInput(){
        return input;
    }

private:
    void onWindowSizeChange();

    static void windowSizeChange(
        GLFWwindow* window,
        int width,
        int height
    );

    static void scrollCallback(GLFWwindow* window, double xOffset, double yOffset);

private:
    int width;
    int height;
    std::string title;
    Input input;
};