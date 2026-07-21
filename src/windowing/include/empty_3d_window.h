#pragma once

#include "app.h"
#include "circle_renderer.h"
#include "color_utils.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "camera.h"

#include "scalars_math.h"
#include "window.h"

#include <vector>


class Empty3D : public Window {
private:


    std::vector<float3> positons;
    std::vector<float3> velocities;
    std::vector<float3> forces;



protected:
    int onUpdate(float deltaTime)
    {
        lineRenderer.clear();
        circleRenderer.clear();





        GraphicsData graphics;

        // Draw the falling ball
        graphics.addCircle(float3::Zero, 1.0f, Colors::White);

        // Draw ground reference line at y = 0
        graphics.addLine(
            float3(-2.0f, 0.0f, 0.0f),
            float3( 2.0f, 0.0f, 0.0f),
            Colors::Orange
        );

        lineRenderer.loadGraphicsData(graphics);
        circleRenderer.loadGraphicsData(graphics);

        return 0;
    }

    




public:
    Empty3D(
        Application* app,
        int width = 1200,
        int height = 980,
        const std::string& title = "Gravity Window"
    ) : Window(app, width, height, title),
        lineRenderer(this),
        gridRenderer(this),
        circleRenderer(this)
    {
        camera.resize(width, height);
        camera.setPosition(float3(1, 1, 3));

    }
    
private:
    Camera camera;
    GridRenderer gridRenderer;
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;

protected:
    std::vector<InterfaceRenderer*> get3DRenderers()
    {
        std::vector<InterfaceRenderer*> renderers;
        renderers.push_back(&gridRenderer);
        renderers.push_back(&lineRenderer);
        renderers.push_back(&circleRenderer);

        return renderers;
    }

    Camera* getCamera()
    {
        return &camera;
    }

};