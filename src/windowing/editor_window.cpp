#include "editor_window.h"
#include "camera.h"
#include "color_utils.h"
#include "user_input.h"
#include "graphics_data.h"
#include "interface_renderer.h"
#include <vector>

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

