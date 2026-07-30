#pragma once


#include "app.h"
#include "circle_renderer.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "camera.h"

#include "editor.h"
#include "triangle_renderer.h"
#include "window.h"

#include <vector>

class EditorWindow : public Window {

public:
    EditorWindow(
        Application* app,
        int width = 1200,
        int height = 980,
        const std::string& title = "EditorWindow"
    ) : Window(app, width, height, title), lineRenderer(this), gridRenderer(this), circleRenderer(this), triangleRenderer(this), editor(app, this)
    {
        camera.resize(width, height);

        getInput()->addKey("e");
        getInput()->addKey("t");
        getInput()->addKey("r");
        getInput()->addKey("s");
        getInput()->addKey("m");
        getInput()->addKey("left_ctrl");
    }

    
    /*~EditorWindow(){
        // destructors of renderes ran, but context was not current.
        // adding this:
            useCurrentContext();
        // resolved the problem, but now renderes take a context in their constructors, and now are guarded during destruction.
    }*/

    Camera* getCamera() final override;


protected:
    int onUpdate(float deltaTime) final override;
    std::vector<InterfaceRenderer*> get3DRenderers() final override;

private:
    Editor editor;

    Camera camera;
    GridRenderer gridRenderer;
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;
    TriangleRenderer triangleRenderer;


};