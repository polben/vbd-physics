#pragma once

#include "opengl_context.h"
#include <GLFW/glfw3.h>

class TestContext : public OpenglContext {

public:
    TestContext(Application* app) : OpenglContext(app){
        
        ActivateContext active(this);

        if (!gladLoadGL(
                reinterpret_cast<GLADloadfunc>(
                    glfwGetProcAddress)))
        {
            std::cerr << "Failed to initialize GLAD for test context\n";
        }

    }

    int contextUpdate(float deltaTime) final override{
        return 0;
    }

};