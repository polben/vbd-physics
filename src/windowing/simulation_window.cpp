#include "simulation_window.h"
#include "app.h"
#include "color_utils.h"
#include "interface_renderer.h"
#include "scalars_math.h"
#include "physics.h"

#include <vector>

#include "imgui.h"

SimulationWindow::SimulationWindow( 
    Application* app,       
    int width,
    int height,
    const std::string& title
    ) : Window(app, width, height, title), gridRenderer(this), lineRenderer(this), circleRenderer(this), physicsSimulation(app)
{
    camera.resize(width, height);
}

static void drawAabb(
    LineRenderer& lineRenderer,
    const aabb& bounds,
    const float3& color
);

int SimulationWindow::onUpdate(float deltaTime)
{
    lineRenderer.clear();
    circleRenderer.clear();

    float simDelta = 0.01f;
    int subSteps = 3;
   
    aabb bounds = aabb(float3(-10, 0, -10), float3(10, 20, 10));
    physicsSimulation.progress(simDelta, subSteps, bounds);


    const std::vector<float3>& positions = physicsSimulation.getPositions();
    const std::vector<particleinfo> pinfos = physicsSimulation.GetInfos();

    for (size_t i = 0; i < positions.size(); i++)
    {
        circleRenderer.addCircle(
            positions[i],
            pinfos[i].radius,
            Colors::Pink
        );
    }

    drawAabb(lineRenderer, bounds, Colors::White);

    ImGui::Begin("Sim");

    ImGui::Text("3D UI");

    static float gridSize = 1.0f;
    ImGui::SliderFloat(
        "Grid size",
        &gridSize,
        0.1f,
        10.0f
    );

    if (ImGui::Button("Reset camera"))
    {
        // Reset camera here.
        std::cout << "click" << std::endl;
    }

    ImGui::End();

    return 0;
}

static void drawAabb(
    LineRenderer& lineRenderer,
    const aabb& bounds,
    const float3& color
)
{
    const float3 p000(bounds.min.x, bounds.min.y, bounds.min.z);
    const float3 p100(bounds.max.x, bounds.min.y, bounds.min.z);
    const float3 p010(bounds.min.x, bounds.max.y, bounds.min.z);
    const float3 p110(bounds.max.x, bounds.max.y, bounds.min.z);

    const float3 p001(bounds.min.x, bounds.min.y, bounds.max.z);
    const float3 p101(bounds.max.x, bounds.min.y, bounds.max.z);
    const float3 p011(bounds.min.x, bounds.max.y, bounds.max.z);
    const float3 p111(bounds.max.x, bounds.max.y, bounds.max.z);

    // Bottom face
    lineRenderer.addLine(p000, p100, color);
    lineRenderer.addLine(p100, p101, color);
    lineRenderer.addLine(p101, p001, color);
    lineRenderer.addLine(p001, p000, color);

    // Top face
    lineRenderer.addLine(p010, p110, color);
    lineRenderer.addLine(p110, p111, color);
    lineRenderer.addLine(p111, p011, color);
    lineRenderer.addLine(p011, p010, color);

    // Vertical edges
    lineRenderer.addLine(p000, p010, color);
    lineRenderer.addLine(p100, p110, color);
    lineRenderer.addLine(p101, p111, color);
    lineRenderer.addLine(p001, p011, color);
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
