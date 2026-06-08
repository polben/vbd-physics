#include "circle_renderer.h"
#include "render_window.h"
#include "line_renderer.h"

int main()
{
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;
    
    RenderWindow window(
        1280,
        720,
        "Line Renderer Test",
        circleRenderer
    );

    if (!window.create())
    {
        return 1;
    }

    window.run();

    return 0;
}