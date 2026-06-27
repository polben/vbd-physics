#include "simulation_window.h"
#include "color_utils.h"
#include "interface_renderer.h"
#include "line_utils.h"

#include <cmath>
#include <vector>

int SimulationWindow::onUpdate(float deltaTime)
{
    lineRenderer.clear();
    circleRenderer.clear();

    computeBackend.update();

    const std::vector<float3>& positions = computeBackend.getPositions();
    const std::vector<float>& radii = computeBackend.getRadii();

    for (size_t i = 0; i < positions.size(); i++)
    {
        circleRenderer.addCircle(
            positions[i],
            radii[i],
            Colors::Pink
        );
    }

    lineRenderer.addLine(float3(-5.0f, -3.0f, 0.0f), float3( 5.0f, -3.0f, 0.0f), Colors::Yellow);
    lineRenderer.addLine(float3( 5.0f, -3.0f, 0.0f), float3( 5.0f,  3.0f, 0.0f), Colors::Yellow);
    lineRenderer.addLine(float3( 5.0f,  3.0f, 0.0f), float3(-5.0f,  3.0f, 0.0f), Colors::Yellow);
    lineRenderer.addLine(float3(-5.0f,  3.0f, 0.0f), float3(-5.0f, -3.0f, 0.0f), Colors::Yellow);

    return 0;
}

std::vector<InterfaceRenderer*> SimulationWindow::get3DRenderers()
{
    std::vector<InterfaceRenderer*> renderers;
    renderers.push_back(&gridRenderer);
    renderers.push_back(&lineRenderer);
    renderers.push_back(&circleRenderer);

    return renderers;
}

Camera* SimulationWindow::getCamera(){
    return &camera;
}

void SimulationWindow::onTerminate()
{

}
