#pragma once

#include "camera.h"

#include "circle_renderer.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"

#include "editor.h"
#include "window.h"

#include <vector>

class EditorWindow : public Window {

public:
    EditorWindow(
    int width = 1200,
    int height = 980,
    const std::string& title = "EditorWindow"
    ) : Window(
        width,
        height,
        title
    ) {
        camera.resize(width, height);

        // set keys to query
        Input& input = getInput();
        input.addKey("w");
        input.addKey("a");
        input.addKey("s");
        input.addKey("d");
    }


protected:
    int onUpdate(float deltaTime) final override;
    std::vector<InterfaceRenderer*> get3DRenderers() final override;
    Camera* getCamera() final override;

private:
    Editor editor;

    Camera camera;
    GridRenderer gridRenderer;
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;


};