#include "editor_window.h"
#include "camera.h"
#include "scalars_math.h"
#include "user_input.h"
#include "graphics_data.h"
#include "interface_renderer.h"
#include <vector>

EditorWindow::EditorWindow(
    Application* app,
    int width,
    int height,
    const std::string& title
) : Window(app, width, height, title), lineRenderer(this), gridRenderer(this), circleRenderer(this), triangleRenderer(this), editor(app, this)
{
    camera.resize(width, height);
    camera.setPosition(float3(2, 3, 5  ));

    getInput()->addKey("e");
    getInput()->addKey("t");
    getInput()->addKey("r");
    getInput()->addKey("s");
    getInput()->addKey("m");
    getInput()->addKey("u");
    getInput()->addKey("left_ctrl");
}

int EditorWindow::onUpdate(float deltaTime)
{
    lineRenderer.clear();
    circleRenderer.clear();

    UserInput* currentInput = getInput();
    
    GraphicsData drawData = GraphicsData::Empty;
    editor.update(currentInput, getCamera(),&drawData, &drawData);


    lineRenderer.loadGraphicsData(drawData);
    circleRenderer.loadGraphicsData(drawData);
    triangleRenderer.loadGraphicsData(drawData);
    

    return 0;
}



std::vector<InterfaceRenderer*> EditorWindow::get3DRenderers()
{
    std::vector<InterfaceRenderer*> renderers;
    renderers.push_back(&gridRenderer);
    renderers.push_back(&lineRenderer);
    renderers.push_back(&circleRenderer);
    renderers.push_back(&triangleRenderer);

    return renderers;
}

Camera* EditorWindow::getCamera(){
    return &camera;
}

