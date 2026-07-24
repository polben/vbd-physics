#pragma once

#include <string>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <vector>
#include "camera.h"
#include "interface_renderer.h"
#include "opengl_context.h"
#include "input.h"

class ImGuiContext;

class Window : public OpenglContext{

public:
    Window(
        Application* app,
        int width = 640,
        int height = 480,
        const std::string& title = "GLFW Window"
    );

    ~Window();
    
    void SetCameraView(Camera* camera){
        Camera* currentCamera = getCamera();

        if(currentCamera == nullptr){
            std::cerr << "Cannot set camera, current camera is nullptr" << std::endl;
            return;
        }

        currentCamera->setPosition(camera->GetPosition());
        currentCamera->SetRotation(camera->GetRotation());
    }

    virtual Camera* getCamera(){
        return nullptr;
    };

protected:
    int contextUpdate(float deltaTime) override final;
    
    virtual int onUpdate(float deltaTime) = 0;
    virtual void onRender2D() {

    };
    virtual std::vector<InterfaceRenderer*> get3DRenderers() {
        return {};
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

    bool initializeImGui();
    void shutdownImGui();

    ImGuiContext* imguiContext = nullptr;

    bool imguiGlfwInitialized = false;
    bool imguiOpenGLInitialized = false;
};