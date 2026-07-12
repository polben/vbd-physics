#pragma once

#include "circle_renderer.h"
#include "color_utils.h"
#include "epsilon_integrator.h"
#include "explicit_euler.h"
#include "grid_renderer.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "camera.h"

#include "path_integrator.h"
#include "pbd_integrator.h"
#include "scalars_math.h"
#include "substepped_integrator.h"
#include "taylor_integrator.h"
#include "window.h"

#include <memory>
#include <vector>

#include "base_integrator.h"
#include "explicit_euler.h"
#include "velocity_verlet.h"

class ExperimentalWindow : public Window {

public:
    ExperimentalWindow(
        int width = 1200,
        int height = 980,
        const std::string& title = "Different integrators"
    ) : Window(width, height, title),
        lineRenderer(this),
        gridRenderer(this),
        circleRenderer(this)
    {
        camera.resize(width, height);
        camera.setPosition(float3(0, 2, 7));

        IntegrationSettings rare(
            0.01, // 0.001
            10000 // 400.000
        );

        IntegrationSettings medium(
            0.005,
            30000
        );

        IntegrationSettings welldone(
            0.001,
            1000000
        );

        

        // refrence
        //integrators.push_back(std::make_unique<VelocityVerlet>(rare));
        

        //integrators.push_back(std::make_unique<ExplicitEuler>(settings));
        //integrators.push_back(std::make_unique<TaylorIntegrator>(welldone));
        //integrators.push_back(std::make_unique<PathIntegrator>(rare));
        //integrators.push_back(std::make_unique<DualIntegrator<2>>(welldone));
        integrators.push_back(std::make_unique<SubsteppedSemiImplicitEuler<10>>(welldone)); // jesus, holds up, beats everything i did here


        

    }

    

protected:
    int onUpdate(float deltaTime)
    {

        for(std::unique_ptr<BaseIntegrator>& integrator : integrators){
            integrator->step(deltaTime);
        }



        lineRenderer.clear();
        circleRenderer.clear();

        GraphicsData graphics;

      


        for(std::unique_ptr<BaseIntegrator>& integrator : integrators){
            std::vector<float3>& positions = integrator->getPositions();
            std::vector<Spring>& springs = integrator->getSprings();

            for (const float3& position : positions) {
                graphics.addCircle(
                    position,
                    integrator->positionSize(),
                    integrator->getColor()
                );
            }

            for (const Spring& spring : springs) {
                graphics.addLine(
                    positions[spring.particleA],
                    positions[spring.particleB],
                    integrator->getColor()
                );
            }
        }
        

        lineRenderer.loadGraphicsData(graphics);
        circleRenderer.loadGraphicsData(graphics);

        return 0;
    }

    





    
private:
    Camera camera;

    GridRenderer gridRenderer;
    LineRenderer lineRenderer;
    CircleRenderer circleRenderer;

    std::vector<std::unique_ptr<BaseIntegrator>> integrators;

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