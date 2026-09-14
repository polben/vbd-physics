#pragma once

#include <memory>
#include <vector>
#include "opengl_context.h"

class Application{

public:
    Application();
    ~Application();

    void run();
    bool test();
    void init();

    template<typename T>
    [[nodiscard]]
    OpenglContext* AddContext(Application* app){

        static_assert(
            std::is_base_of_v<OpenglContext, T>,
            "T must derive from OpenglContext"
        );

        if(contexts.empty()){
            contexts.push_back(std::make_unique<T>(this));
            return contexts.back().get();

        }else{
            pendingContexts.push_back(std::make_unique<T>(this));
            return pendingContexts.back().get();
        }

    }


private:
    static void glfwErrorCallback(int error, const char* description);


private:
    std::vector<std::unique_ptr<OpenglContext>> contexts;
    std::vector<std::unique_ptr<OpenglContext>> pendingContexts;
    bool startup;
    
};