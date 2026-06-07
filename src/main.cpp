#include "render_window.h"
#include "line_renderer.h"

int main()
{
    LineRenderer lineRenderer;

    RenderWindow window(
        1280,
        720,
        "Line Renderer Test",
        lineRenderer
    );

    if (!window.create())
    {
        return 1;
    }

    window.run();

    return 0;
}