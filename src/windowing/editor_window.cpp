#include "editor_window.h"
#include "interface_renderer.h"

#include <cmath>
#include <vector>

void EditorWindow::onUpdate(float deltaTime)
{
    Input input = updateInput(deltaTime);

    lineRenderer.clear();
    circleRenderer.clear();

    editor.update(input);

    std::vector<float3> lines = editor.getRenderLines();
    std::vector<float3> colors = editor.getRenderColors();

    if (!ray::equal(input.mouseRay, ray::NullRay())) {
        const float rayStartDistance = 0.15f;
        const float rayLength = 25.0f;
        const float crossSize = 0.1f;

        const float3 rayStart =
            input.mouseRay.origin + input.mouseRay.dir * rayStartDistance;

        const float3 rayEnd =
            input.mouseRay.origin + input.mouseRay.dir * rayLength;

        const float3 rayColor = float3(1.0f, 1.0f, 0.0f);

        // Main mouse ray
        lines.push_back(rayStart);
        lines.push_back(rayEnd);
        colors.push_back(rayColor);
        colors.push_back(rayColor);

        // Small cross at ray end - X
        lines.push_back(rayEnd + float3::X * crossSize);
        lines.push_back(rayEnd - float3::X * crossSize);
        colors.push_back(rayColor);
        colors.push_back(rayColor);

        // Small cross at ray end - Y
        lines.push_back(rayEnd + float3::Y * crossSize);
        lines.push_back(rayEnd - float3::Y * crossSize);
        colors.push_back(rayColor);
        colors.push_back(rayColor);

        // Small cross at ray end - Z
        lines.push_back(rayEnd + float3::Z * crossSize);
        lines.push_back(rayEnd - float3::Z * crossSize);
        colors.push_back(rayColor);
        colors.push_back(rayColor);
    }

    for (int i = 0; i + 1 < lines.size() && i + 1 < colors.size(); i += 2) {
        lineRenderer.addLine(lines[i], lines[i + 1], colors[i], colors[i + 1]);
    }
}

void EditorWindow::onRender()
{
    render(getRenderers(), camera);
}

void EditorWindow::onTerminate()
{

}

std::vector<InterfaceRenderer*> EditorWindow::getRenderers()
{
    std::vector<InterfaceRenderer*> renderers;
    renderers.push_back(&gridRenderer);
    renderers.push_back(&lineRenderer);
    renderers.push_back(&circleRenderer);

    return renderers;
}

void EditorWindow::onCameraChange()
{
    GLFWwindow* window = getWindowPointer();

    int framebufferWidth = 0;
    int framebufferHeight = 0;

    glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);

    camera.resize(framebufferWidth, framebufferHeight);
}

Input EditorWindow::updateInput(float deltaTime)
{
    GLFWwindow* window = getWindowPointer();

    Input input;

    double mouseX = 0.0;
    double mouseY = 0.0;
    glfwGetCursorPos(window, &mouseX, &mouseY);

    int windowWidth = 0;
    int windowHeight = 0;
    glfwGetWindowSize(window, &windowWidth, &windowHeight);

    int framebufferWidth = 0;
    int framebufferHeight = 0;
    glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);

    const float scaleX =
        windowWidth > 0
            ? static_cast<float>(framebufferWidth) / static_cast<float>(windowWidth)
            : 1.0f;

    const float scaleY =
        windowHeight > 0
            ? static_cast<float>(framebufferHeight) / static_cast<float>(windowHeight)
            : 1.0f;

    const float mouseFramebufferX =
        static_cast<float>(mouseX) * scaleX;

    const float mouseFramebufferY =
        static_cast<float>(mouseY) * scaleY;

    camera.resize(framebufferWidth, framebufferHeight);

    input.leftMouseDown =
        glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;

    input.rightMouseDown =
        glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;

    input.mousePosition = float3(
        mouseFramebufferX,
        mouseFramebufferY,
        0.0f
    );

    input.windowSize = float3(
        static_cast<float>(framebufferWidth),
        static_cast<float>(framebufferHeight),
        0.0f
    );

    const bool cinematicMode = true;
        // glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS;

    const float activeMouseSens =
        cinematicMode ? cinematicMouseSens : mouseSens;

    const float rawXDelta =
        static_cast<float>(mouseX - m_lastMouseX) * activeMouseSens;

    const float rawYDelta =
        static_cast<float>(mouseY - m_lastMouseY) * activeMouseSens;

    input.mouseDelta = float3(rawXDelta, rawYDelta, 0.0f);

    if (!input.rightMouseDown)
    {
        m_lastMouseX = mouseX;
        m_lastMouseY = mouseY;
        m_firstMouse = true;

        m_smoothedMouseXDelta = 0.0f;
        m_smoothedMouseYDelta = 0.0f;

        input.mouseRay = camera.screenPointToRay(
            mouseFramebufferX,
            mouseFramebufferY
        );

        return input;
    }

    if (m_firstMouse)
    {
        m_lastMouseX = mouseX;
        m_lastMouseY = mouseY;
        m_firstMouse = false;

        m_smoothedMouseXDelta = 0.0f;
        m_smoothedMouseYDelta = 0.0f;

        input.mouseDelta = float3(0.0f);

        input.mouseRay = camera.screenPointToRay(
            mouseFramebufferX,
            mouseFramebufferY
        );

        return input;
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

    m_lastMouseX = mouseX;
    m_lastMouseY = mouseY;

    float xDelta = rawXDelta;
    float yDelta = rawYDelta;

    if (cinematicMode)
    {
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
        m_smoothedMouseXDelta = rawXDelta;
        m_smoothedMouseYDelta = rawYDelta;
    }

    camera.updateView(-xDelta, -yDelta);

    // Right mouse controls the camera, so block editor dragging.
    input.mouseDelta = float3(0.0f);

    // Important: calculate ray AFTER camera movement/view update.
    input.mouseRay = camera.screenPointToRay(
        mouseFramebufferX,
        mouseFramebufferY
    );

    return input;
}