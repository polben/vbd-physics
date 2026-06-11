#pragma once

#include <memory>
#include <vector>
#include "window.h"


#include "opengl_window.h"

class Application{

public:
    Application();
    ~Application();

    void run();

    void openWindow(std::unique_ptr<Window> window);
private:
    static void glfwErrorCallback(int error, const char* description);


private:
    std::vector<std::unique_ptr<Window>> appWindows;
    bool startup;
};