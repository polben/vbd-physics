#include "editor_window.h"
#include "camera.h"
#include "user_input.h"
#include "graphics_data.h"
#include "interface_renderer.h"
#include <vector>

int EditorWindow::onUpdate(float deltaTime)
{
    lineRenderer.clear();
    circleRenderer.clear();

    UserInput* currentInput = getInput();
    
    editor.update(currentInput, getCamera());

    GraphicsData editorGraphicsData = editor.getDrawData(currentInput);

    lineRenderer.loadGraphicsData(editorGraphicsData);
    circleRenderer.loadGraphicsData(editorGraphicsData);

    //std::cout << lineRenderer.getLineCount() << std::endl;
    return 0;
}



std::vector<InterfaceRenderer*> EditorWindow::get3DRenderers()
{
    std::vector<InterfaceRenderer*> renderers;
    renderers.push_back(&gridRenderer);
    renderers.push_back(&lineRenderer);
    renderers.push_back(&circleRenderer);

    return renderers;
}

Camera* EditorWindow::getCamera(){
    return &camera;
}

