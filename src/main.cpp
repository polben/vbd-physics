#include "circle_renderer.h"
#include "render_window.h"
#include "line_renderer.h"
#include "mesh_renderer.h"

int main()
{
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;
    MeshRenderer meshRenderer;
    
    RenderWindow window(
        1280,
        720,
        "Line Renderer Test",
        meshRenderer
    );

    if (!window.create())
    {
        return 1;
    }

    window.run();

    return 0;
}