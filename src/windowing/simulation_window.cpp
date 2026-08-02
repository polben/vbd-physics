#include "simulation_window.h"
#include "app.h"
#include "color_utils.h"
#include "fem_binder.h"
#include "graphics_data.h"
#include "interface_renderer.h"
#include "scalars_math.h"
#include "physics.h"

#include <vector>

#include "simulation_settings.h"
#include "triangle_renderer.h"

#include "editor.h"

SimulationWindow::SimulationWindow( 
    Application* app,       
    int width,
    int height,
    const std::string& title
    ) : Window(app, width, height, title), gridRenderer(this), lineRenderer(this), circleRenderer(this), triangleRenderer(this)
{
    camera.resize(width, height);

    std::cout << "Press space to start and pause the simulation" << std::endl;
    getInput()->addKey("space");

}

SimulationWindow::~SimulationWindow(){
    if(physicsPointer){
        physicsPointer->GetEditorPointer()->GetScene()->Close();
    }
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

    if(!physicsPointer){
        std::cerr << "No physics instance associated with physics window" << std::endl;
        return 1;
    } 
   
    SimulationSettings* currentSettings = physicsPointer->GetGlobalSettings();
    drawAabb(lineRenderer, currentSettings->bounds, Colors::White);

    if(physicsPointer){

        if(!stageInitialized){
            Scene* currentScene = physicsPointer->GetEditorPointer()->GetScene();

            currentScene->GetStagePointer()->SetStartTimeCode(1);
            currentScene->GetStagePointer()->SetEndTimeCode(300);
            currentScene->GetStagePointer()->SetTimeCodesPerSecond(100);

            stageInitialized = true;
        }

        if(getInput()->isReleased("space")){
            paused = !paused;
        }

        if(!paused){
            physicsPointer->progress();
        }

        WriteMeshesToStage(physicsPointer, physicsPointer->GetEditorPointer());

        GraphicsData physicsGraphics = physicsPointer->GetGraphics();

        FemBinder* physicsBinder = physicsPointer->GetFemBinder();
        physicsBinder->DrawMeshes(&physicsGraphics);

        lineRenderer.loadGraphicsData(physicsGraphics);
        circleRenderer.loadGraphicsData(physicsGraphics);
        triangleRenderer.loadGraphicsData(physicsGraphics);
        
    }else{
        std::cout << "Simulation View: No physics instance" << std::endl;
        return 1;
    }
    

    return 0;
}

void SimulationWindow::WriteMeshesToStage(Physics* physics, Editor* editor)
{
    FemBinder* femBinder = physics->GetFemBinder();
    
    std::vector<float3> positions = physics->getPositions();

    for (const MeshBinding& binding : femBinder->GetMeshBindings())
    {
        const PolyMesh& polyMesh = binding.mesh->GetPolyMesh();

        const auto& binds = binding.bindings;

        std::vector<float3> newPositions;
        newPositions.reserve(binds.size());

        for (const VertexBind& bind : binds)
        {
            float3 world =
                positions[bind.particleIndex] + bind.offset;

            pxr::GfVec3d p(world.x, world.y, world.z);

            pxr::GfVec3d local = polyMesh.GetWorldToLocal().Transform(p);

            newPositions.push_back(float3(local[0], local[1],local[2]));
        }

        Scene* currentScene = editor->GetScene();
        polyMesh.WriteAnimationFrame(currentScene->GetStagePointer(), physics->GetFrameNumber(), newPositions);

        
    }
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
    renderers.push_back(&triangleRenderer);

    return renderers;
}

Camera* SimulationWindow::getCamera(){
    return &camera;
}
