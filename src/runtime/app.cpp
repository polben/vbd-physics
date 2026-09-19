#include "app.h"

#include <algorithm>
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <iostream>
#include <memory>

#include <chrono>
#include <thread>

#include "activate_context.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "editor_window.h"
#include "empty_3d_window.h"
#include "opengl_context.h"
#include "experimental_sim_window.h"
#include "simulation_window.h"
#include "test_compute_utilities.h"
#include "test_context.h"


Application::Application() {

    // Uses dedicated GPU    
    bool beastMode = true;
    // some shaders wont compile, glLinkProgram() loops for long long time on alder lake

    // Must happen before glfwInit()/context creation.
    if(beastMode){
        setenv("__NV_PRIME_RENDER_OFFLOAD", "1", 1);
        setenv("__GLX_VENDOR_LIBRARY_NAME", "nvidia", 1);
    }




    glfwSetErrorCallback(Application::glfwErrorCallback);

    startup = glfwInit();

    if (!startup)
    {
        std::cerr << "Cannot run application, startup failed" << std::endl;
        return;
    }

    if (!startup) {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);


}

Application::~Application()
{
    contexts.clear();

    if (startup)
    {
        glfwTerminate();
    }
}

bool Application::test(){
    std::cout << "Running tests\n";

    std::unique_ptr<OpenglContext> testContext = std::make_unique<TestContext>(this);

    ActivateContext active(testContext.get());

    testContext->update();

    
    std::unique_ptr<ComputeBufferManager> bm = std::make_unique<ComputeBufferManager>(testContext.get());
    std::unique_ptr<ComputeDispatcher> dispatcher = std::make_unique<ComputeDispatcher>(testContext.get(), bm.get());

     
    
    if(!ComputeUtilTest::TestComputeUtils(dispatcher)){
        return false;
    }
    

    
    

    

    return true;
}

void Application::init(){
   
}

void Application::run()
{
    

    auto tmp = AddContext<EditorWindow>(this);
    //auto tmp = AddContext<SimulationWindow>(this);
    //auto tmp = AddContext<ExperimentalWindow>(this);
    
    constexpr double targetFPS = 60.0;
    constexpr double targetFrameTime = 1.0 / targetFPS;

    double lastFrameTime = glfwGetTime();

    double debugTimer = glfwGetTime();
    int frameCount = 0;

    while (!contexts.empty())
    {

        for(std::unique_ptr<OpenglContext>& pendingContext : pendingContexts){
            contexts.push_back(std::move(pendingContext));
        }

        pendingContexts.clear();

        const double frameStart = glfwGetTime();

        glfwPollEvents();

        const double deltaTime = frameStart - lastFrameTime;
        lastFrameTime = frameStart;

        for (auto it = contexts.begin(); it != contexts.end(); )
        {
            OpenglContext& context = **it;

            
            context.update();

            
            if (context.shouldTerminate())
            {
                it = contexts.erase(it);
                continue;
            }

            GLenum err;
            while ((err = glGetError()) != GL_NO_ERROR)
            {
                std::cerr << "OpenGL error after glDispatchCompute: 0x"
                        << std::hex << err << std::dec << '\n';
            }

            ++it;
        }

        

        const double workEnd = glfwGetTime();
        const double workDuration = workEnd - frameStart;
        const double remainingTime = targetFrameTime - workDuration;

        if (remainingTime > 0.0)
        {
            std::this_thread::sleep_for(
                std::chrono::duration<double>(remainingTime)
            );
        }

        frameCount++;

        const double now = glfwGetTime();
        const double debugElapsed = now - debugTimer;

        if (debugElapsed >= 1.0)
        {
            const double fps = static_cast<double>(frameCount) / debugElapsed;

            std::cout
                << "Running"
                << " | GL Contexts: " << contexts.size()
                << " | FPS: " << static_cast<int>(fps)
                << std::endl;

            frameCount = 0;
            debugTimer = now;
        }
    }
}

void Application::glfwErrorCallback(
    int error,
    const char* description
) {
    std::cerr << "GLFW Error "
              << error
              << ": "
              << description
              << '\n';
}