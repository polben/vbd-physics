#pragma once


#include "circle_renderer.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "camera.h"

#include "editor/editor.h"
#include "window.h"

#include <vector>

class EditorWindow : public Window {

public:
    EditorWindow(
    int width = 1200,
    int height = 980,
    const std::string& title = "EditorWindow"
    ) : Window(width, height, title), lineRenderer(this), gridRenderer(this), circleRenderer(this)
    {
        camera.resize(width, height);
    }

    
    /*~EditorWindow(){
        // destructors of renderes ran, but context was not current.
        // adding this:
            useCurrentContext();
        // resolved the problem, but now renderes take a context in their constructors, and now are guarded during destruction.
    }*/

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