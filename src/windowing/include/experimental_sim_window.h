#pragma once

#include "app.h"
#include "circle_renderer.h"
#include "color_utils.h"
#include "dual_integrator.h"
#include "energy_integrator.h"
#include "explicit_euler.h"
#include "grid_renderer.h"
#include "gradient_integrator.h"
#include "incremental_potential.h"
#include "interface_renderer.h"
#include "line_renderer.h"
#include "camera.h"

#include "path_integrator.h"
#include "pbd_integrator.h"
#include "predictor_integrator.h"
#include "scalars_math.h"
#include "substepped_integrator.h"
#include "taylor_integrator.h"
#include "window.h"

#include <limits>
#include <memory>
#include <vector>

#include "base_integrator.h"
#include "explicit_euler.h"
#include "velocity_verlet.h"

class ExperimentalWindow : public Window {

public:
    bool showPathHistory = true;
    float simSpeed = 1;

    ExperimentalWindow(
        Application* app,
        int width = 1200,
        int height = 980,
        const std::string& title = "Different integrators"
    ) : Window(app, width, height, title),
        lineRenderer(this),
        gridRenderer(this),
        circleRenderer(this)
    {
        camera.resize(width, height);
        camera.setPosition(float3(0, 5, 10));

        IntegrationSettings rare(
            0.01, // 0.001
            1000 // 400.000
        );

        IntegrationSettings medium(
            0.005,
            30000
        );

        IntegrationSettings welldone(
            0.01,
            100000
        );
        welldone.groundStiffness = welldone.springStiffness;

        
        // 1000 substepped verlet and semi implicit gives the same path

        // refrence
        //integrators.push_back(std::make_unique<VelocityVerlet<1000>>(rare));
        

        // any better to use derivatives?
        /*
        integrators.push_back(std::make_unique<TaylorIntegrator>(welldone));
        integrators.push_back(std::make_unique<SubsteppedSemiImplicitEuler<1>>(welldone));
        */

        //integrators.push_back(std::make_unique<PathIntegrator>(rare));
        //integrators.push_back(std::make_unique<DualIntegrator<1>>(welldone)); // 2 = taylor
        //integrators.push_back(std::make_unique<PredictorIntegrator<5>>(rare)); // 2 = taylor

        //integrators.push_back(std::make_unique<PBDIntegrator<1>>(welldone)); // 2 = taylor

        
        
        // how weird that these two behave almost identical, with different number of substeps
        
        //integrators.push_back(std::make_unique<SubsteppedSemiImplicitEuler<20>>(welldone));
        //integrators.push_back(std::make_unique<SubsteppedSemiImplicitEuler<10>>(welldone));
        integrators.push_back(std::make_unique<IncrementalPotential>(welldone));
        


        

    }

    

protected:

    int onUpdate(float deltaTime)
    {

        for(std::unique_ptr<BaseIntegrator>& integrator : integrators){
            integrator->step(deltaTime * simSpeed, getInput());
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

            if(integrator->drawPastTrajectories){
                for(int i = 0; i < integrator->positionHistory.size() - 1; i++){
                    std::vector<float3>& t0 = integrator->positionHistory[i];
                    std::vector<float3>& tNext = integrator->positionHistory[i+1];

                    for(int j = 0; j < t0.size(); j++){
                        graphics.addLine(t0[j], tNext[j], integrator->getColor());
                    }
                }
            }

            if(integrator->drawFutureTrajectories){
                graphics.Add(integrator->drawIntegrationTrajectories());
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