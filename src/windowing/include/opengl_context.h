#pragma once

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <iostream>

class OpenglContext {

public:
    OpenglContext()
        : initialized(false),
          context(nullptr),
          lastFrameTime(0.0),
          terminateFlag(false)
    {
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);

        context = glfwCreateWindow(1, 1, "", nullptr, nullptr);
        if (context == nullptr) {
            std::cout << "Failed to create a context" << std::endl;
        }else{
            useCurrentContext();
        }


    }

    ~OpenglContext() {
        if (context) {
            glfwDestroyWindow(context);
            context = nullptr;
        }
    }

protected:
    virtual int contextUpdate(float deltaTime) = 0;
    
    virtual int onInit() {
        return 0;
    };
    virtual void onTerminate() {
    };

public:
    int update() {
        if (context == nullptr || shouldTerminate()) {
            std::cout << "Update: Context is terminating" << std::endl;
            return 1;
        }

        GLFWwindow* previousContext = glfwGetCurrentContext();

        useCurrentContext();

        if(!isInitialized()){
            int initResult = onInit();
            if(initResult != 0){
                std::cout << "Update: Failed to initialize context" << std::endl;
                setTerminate();
                glfwMakeContextCurrent(previousContext);
                return 2;
            }

            initialized = true;
            lastFrameTime = glfwGetTime();
        }

        double currentTime = glfwGetTime();
        float deltaTime = static_cast<float>(currentTime - lastFrameTime);
        lastFrameTime = currentTime;

        
        int onUpdateResult = contextUpdate(deltaTime);
        if(onUpdateResult != 0){
            std::cout << "Update failed" << std::endl;
            glfwMakeContextCurrent(previousContext);
            return 4;
        }

        
        glfwMakeContextCurrent(previousContext);

        return 0;
    }

    void terminate() {
        
        GLFWwindow* previousContext = glfwGetCurrentContext();
        
        if (context) {
            useCurrentContext();

            onTerminate();

            glfwDestroyWindow(context);
            context = nullptr;
        }

        glfwMakeContextCurrent(previousContext);

        initialized = false;
    }

    bool shouldTerminate(){
        return terminateFlag;
    }

    void setTerminate(){
        terminateFlag = true;
    }

    bool isInitialized() {
        return initialized;
    }



protected:
    

    void useCurrentContext() {
        glfwMakeContextCurrent(getContext());
    }

    GLFWwindow* getContext() {
        return context;
    }

private:
    GLFWwindow* context;
    bool initialized;
    double lastFrameTime;
    bool terminateFlag;
};