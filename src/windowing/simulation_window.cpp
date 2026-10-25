#include "simulation_window.h"
#include "app.h"
#include "graphics_data.h"
#include "interface_renderer.h"
#include "scalars_math.h"

#include <memory>
#include <vector>

#include "simulation_container.h"
#include "simulation_settings.h"
#include "triangle_renderer.h"

SimulationWindow::SimulationWindow( 
    Application* app,       
    int width,
    int height,
    const std::string& title
    ) : Window(app, width, height, title), gridRenderer(this), lineRenderer(this), circleRenderer(this), triangleRenderer(this)
{
    camera.resize(width, height);

    camera.setPosition(float3(0.5, 0.5, 5));
    getInput()->addKey("space");
    getInput()->addKey("up");
    getInput()->addKey("down");

    simContainer = std::make_unique<SimulationContainer>(app);

}

SimulationWindow::~SimulationWindow(){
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

    SimulationSettings defaultSettings;
    if(simContainer){
        simContainer->NextFrame(defaultSettings, getInput());
    }

    GraphicsData physicsGraphics = simContainer->GetGraphicsData();

    lineRenderer.loadGraphicsData(physicsGraphics);
    circleRenderer.loadGraphicsData(physicsGraphics);
    triangleRenderer.loadGraphicsData(physicsGraphics);
    

    return 0;
}

std::vector<InterfaceRenderer*> SimulationWindow::get3DRenderers()
{
    std::vector<InterfaceRenderer*> renderers;
    renderers.push_back(&gridRenderer);
    renderers.push_back(&lineRenderer);
    renderers.push_back(&circleRenderer);
    renderers.push_back(&triangleRenderer);

    return renderers;
}

Camera* SimulationWindow::getCamera(){
    return &camera;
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