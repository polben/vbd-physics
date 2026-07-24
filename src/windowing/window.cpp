#include "window.h"

#include "activate_context.h"
#include "camera.h"
#include "interface_renderer.h"
#include <iostream>
#include "opengl_context.h"
#include <GLFW/glfw3.h>
#include <memory>
#include <vector>

#include "imgui.h"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"
#include "user_input.h"

Window::Window(
    Application* app,
    int width,
    int height,
    const std::string& title
) : OpenglContext(app),
    width(width),
    height(height),
    title(title)

{
    userInput = std::make_unique<UserInput>(this);
    
    ActivateContext ctx(this);

    GLFWwindow* context = getContext();

    glfwSetWindowTitle(context, title.c_str());
    glfwShowWindow(context);
    glfwSetWindowSize(context, width, height);

    
    glfwMakeContextCurrent(context);
    glfwSwapInterval(0);

    if (!gladLoadGL(reinterpret_cast<GLADloadfunc>(glfwGetProcAddress)))
    {
        std::cerr << "Failed to initialize GLAD for window\n";
        return;
    }

    glfwSetWindowUserPointer(context, this);


    glfwSetFramebufferSizeCallback(
        context,
        Window::windowSizeChange
    );

    glfwSetScrollCallback(context, scrollCallback);


    int framebufferWidth = 0;
    int framebufferHeight = 0;

    glfwGetFramebufferSize(
        context,
        &framebufferWidth,
        &framebufferHeight
    );

    this->width = framebufferWidth;
    this->height = framebufferHeight;

    glViewport(0, 0, this->width, this->height);

    glEnable(GL_DEPTH_TEST);
    glLineWidth(1.0f);


    // set keys to query
    UserInput* input = getInput();
    input->addKey("w");
    input->addKey("a");
    input->addKey("s");
    input->addKey("d");


    if (!initializeImGui())
    {
        std::cerr << "Failed to initialize ImGui for window: "
                << title << '\n';

        setTerminate();
        return;
    }


    return;
}

Window::~Window(){
    shutdownImGui();
}



// final override, context is opengl context
int Window::contextUpdate(float deltaTime) {
    if(glfwWindowShouldClose(getContext())){
        setTerminate();
        return 0;
    }

    userInput->update(deltaTime);

    ImGui::SetCurrentContext(imguiContext);

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    onUpdate(deltaTime);

    glViewport(0, 0, width, height);

    glClearColor(0.1f, 0.1f, 0.15f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);


    std::vector<InterfaceRenderer* > renderers = get3DRenderers();
    Camera* camera = getCamera();

    if(!renderers.empty() && camera != nullptr){
        camera->updateFromInput(getInput());


        for (InterfaceRenderer* renderer : get3DRenderers())
        {
            if (renderer == nullptr)
            {
                continue;
            }

            if (!renderer->isInited())
            {
                if (!renderer->init())
                {
                    std::cerr << "Renderer initialization failed\n";
                    continue;
                }
            }

            if (!renderer->render(*getCamera()))
            {
                std::cerr << "Renderer render failed\n";
            }
        }
    }

   

    // Derived classes define widgets here.
    //onRender2D();

    // -----------------------------
    // Finish and draw ImGui
    // -----------------------------

    ImGui::SetCurrentContext(imguiContext);

    ImGui::Render();

    // This renders into the framebuffer belonging to the
    // currently active OpenGL context.
    ImGui_ImplOpenGL3_RenderDrawData(
        ImGui::GetDrawData()
    );

    glfwSwapBuffers(getContext());

    return 0;
}

void Window::windowSizeChange(
    GLFWwindow* glfwWindow,
    int width,
    int height
)
{
    Window* renderWindow =
        static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow));

    if (!renderWindow)      
    {
        return;
    }

    renderWindow->width = width;
    renderWindow->height = height;

    if (width <= 0 || height <= 0)
    {
        return;
    }

    GLFWwindow* previousContext = glfwGetCurrentContext();

    glfwMakeContextCurrent(glfwWindow);

    renderWindow->onWindowSizeChange();

    glViewport(0, 0, width, height);

    glfwMakeContextCurrent(previousContext);
}

void Window::onWindowSizeChange()
{
    Camera* camera = getCamera();

    if(camera != nullptr){
        GLFWwindow* window = getContext();

        int framebufferWidth = 0;
        int framebufferHeight = 0;

        glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);

        getCamera()->resize(framebufferWidth, framebufferHeight);
    }
}

void Window::scrollCallback(GLFWwindow* window, double xOffset, double yOffset)
{
    Window* win =
        static_cast<Window*>(glfwGetWindowUserPointer(window));

    if (win == nullptr)
    {
        return;
    }

    win->getInput()->scrollDeltaX += static_cast<float>(xOffset);
    win->getInput()->scrollDeltaY += static_cast<float>(yOffset);
}

bool Window::initializeImGui()
{
    if (imguiContext != nullptr)
    {
        std::cerr << "ImGui already initialized for " << title << '\n';
        return false;
    }

    GLFWwindow* window = getContext();

    if (window == nullptr)
    {
        return false;
    }

    glfwMakeContextCurrent(window);

    IMGUI_CHECKVERSION();

    imguiContext = ImGui::CreateContext();

    if (imguiContext == nullptr)
    {
        return false;
    }

    ImGui::SetCurrentContext(imguiContext);

    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    ImGui::StyleColorsDark();

    if (!ImGui_ImplGlfw_InitForOpenGL(window, true))
    {
        std::cerr << "ImGui GLFW initialization failed\n";

        ImGui::DestroyContext(imguiContext);
        imguiContext = nullptr;

        return false;
    }

    imguiGlfwInitialized = true;

    if (!ImGui_ImplOpenGL3_Init("#version 430 core"))
    {
        std::cerr << "ImGui OpenGL initialization failed\n";

        ImGui_ImplGlfw_Shutdown();
        imguiGlfwInitialized = false;

        ImGui::DestroyContext(imguiContext);
        imguiContext = nullptr;

        return false;
    }

    imguiOpenGLInitialized = true;

    return true;
}

void Window::shutdownImGui()
{
    if (imguiContext == nullptr)
    {
        return;
    }

    GLFWwindow* window = getContext();

    // The matching OpenGL context must still exist.
    if (window != nullptr)
    {
        glfwMakeContextCurrent(window);
    }

    // Backend shutdown functions operate on the current ImGui context.
    ImGui::SetCurrentContext(imguiContext);

    if (imguiOpenGLInitialized)
    {
        ImGui_ImplOpenGL3_Shutdown();
        imguiOpenGLInitialized = false;
    }

    if (imguiGlfwInitialized)
    {
        ImGui_ImplGlfw_Shutdown();
        imguiGlfwInitialized = false;
    }

    ImGui::DestroyContext(imguiContext);
    imguiContext = nullptr;

    // Avoid leaving a dangling current ImGui context.
    ImGui::SetCurrentContext(nullptr);
}