#include "editor_window.h"
#include "camera.h"
#include "interface_renderer.h"
#include "line_utils.h"
#include <vector>

int EditorWindow::onUpdate(float deltaTime)
{
    lineRenderer.clear();
    circleRenderer.clear();

    Input& currentInput = getInput();
    
    editor.update(currentInput, getCamera());

    LineUtils::LineData editorLineData = editor.getDrawData(currentInput);

    const auto& lines = editorLineData.positions;
    const auto& colors = editorLineData.colors;

    for (int i = 0; i + 1 < lines.size() && i + 1 < colors.size(); i += 2) {
        lineRenderer.addLine(lines[i], lines[i + 1], colors[i], colors[i + 1]);
    }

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


