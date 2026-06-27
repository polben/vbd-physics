#pragma once

#include <memory>
#include <vector>
#include "opengl_context.h"
#include "window.h"

class Application{

public:
    Application();
    ~Application();

    void run();

private:
    static void glfwErrorCallback(int error, const char* description);


private:
    std::vector<std::unique_ptr<OpenglContext>> contexts;
    bool startup;
};