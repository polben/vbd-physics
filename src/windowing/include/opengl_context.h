#pragma once

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <iostream>


#include "activate_context.h"


class OpenglContext {

public:
    OpenglContext()
        : context(nullptr),
          lastFrameTime(0.0),
          terminateFlag(false)
    {
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);

        context = glfwCreateWindow(1, 1, "", nullptr, nullptr);
        if (context == nullptr) {
            std::cout << "Failed to create a context" << std::endl;
            return;
        }

        useCurrentContext();


    }

    virtual ~OpenglContext()
    {
        if (!context)
        {
            return;
        }

        GLFWwindow* windowToDestroy = context;

        if (glfwGetCurrentContext() == windowToDestroy)
        {
            glfwMakeContextCurrent(nullptr);
        }

        glfwDestroyWindow(windowToDestroy);
        context = nullptr;
    }

    GLFWwindow* getContext() {
        return context;
    }


protected:
    virtual int contextUpdate(float deltaTime) = 0;
    
public:
    int update() {
        ActivateContext active(this);


        double currentTime = glfwGetTime();
        float deltaTime = static_cast<float>(currentTime - lastFrameTime);
        lastFrameTime = currentTime;

        
        int updateResult = contextUpdate(deltaTime);
        if(updateResult != 0){
            std::cout << "Update failed" << std::endl;
            return 4;
        }

        

        return 0;
    }

    bool shouldTerminate(){
        return terminateFlag;
    }

    void setTerminate(){
        terminateFlag = true;
    }

protected:
    

    void useCurrentContext() {
        glfwMakeContextCurrent(getContext());
    }

    

private:
    GLFWwindow* context;
    double lastFrameTime;
    bool terminateFlag;
};