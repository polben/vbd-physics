#include "editor_window.h"
#include "interface_renderer.h"


void EditorWindow::onUpdate(float deltaTime){
    updateCameraInput(deltaTime);
}

void EditorWindow::onRender(){
    render(getRenderers(), camera);

}

void EditorWindow::onTerminate(){

}

std::vector<InterfaceRenderer*> EditorWindow::getRenderers(){
    std::vector<InterfaceRenderer*> renderers;
    renderers.push_back(&lineRenderer);
    renderers.push_back(&circle_renderer);

    return renderers;
} 

void EditorWindow::onCameraChange(){
    camera.resize(getWidth(), getHeight());
}

void EditorWindow::updateCameraInput(float deltaTime)
{
    GLFWwindow* window = getWindowPointer();


    const bool rightMouseDown =
        glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;

    const bool cinematicMode = true;
        //glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS;

    double mouseX = 0.0;
    double mouseY = 0.0;
    glfwGetCursorPos(window, &mouseX, &mouseY);

    if (!rightMouseDown)
    {
        m_lastMouseX = mouseX;
        m_lastMouseY = mouseY;
        m_firstMouse = true;

        m_smoothedMouseXDelta = 0.0f;
        m_smoothedMouseYDelta = 0.0f;

        return;
    }

    if (m_firstMouse)
    {
        m_lastMouseX = mouseX;
        m_lastMouseY = mouseY;
        m_firstMouse = false;

        m_smoothedMouseXDelta = 0.0f;
        m_smoothedMouseYDelta = 0.0f;
    }

    float forwardDelta = 0.0f;
    float sidewaysDelta = 0.0f;

    const float moveAmount = moveSpeed * deltaTime;

    if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
    {
        forwardDelta += moveAmount;
    }

    if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
    {
        forwardDelta -= moveAmount;
    }

    if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS)
    {
        sidewaysDelta += moveAmount;
    }

    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS)
    {
        sidewaysDelta -= moveAmount;
    }

    camera.updatePosition(-forwardDelta, sidewaysDelta);

    const float activeMouseSens =
        cinematicMode ? cinematicMouseSens : mouseSens;

    const float rawXDelta =
        static_cast<float>(mouseX - m_lastMouseX) * activeMouseSens;

    const float rawYDelta =
        static_cast<float>(mouseY - m_lastMouseY) * activeMouseSens;

    m_lastMouseX = mouseX;
    m_lastMouseY = mouseY;

    float xDelta = rawXDelta;
    float yDelta = rawYDelta;

    if (cinematicMode)
    {
        // Exponential smoothing factor.
        // Higher cinematicSmoothing = faster response.
        const float t = 1.0f - std::exp(-cinematicSmoothing * deltaTime);

        m_smoothedMouseXDelta +=
            (rawXDelta - m_smoothedMouseXDelta) * t;

        m_smoothedMouseYDelta +=
            (rawYDelta - m_smoothedMouseYDelta) * t;

        xDelta = m_smoothedMouseXDelta;
        yDelta = m_smoothedMouseYDelta;
    }
    else
    {
        // Prevent old cinematic smoothing from affecting normal mode.
        m_smoothedMouseXDelta = rawXDelta;
        m_smoothedMouseYDelta = rawYDelta;
    }

    camera.updateView(-xDelta, -yDelta);
}