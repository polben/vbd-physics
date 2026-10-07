#include "simulation_container.h"
#include "activate_context.h"
#include "app.h"
#include "color_utils.h"
#include "compute_buffer_manager.h"
#include "gipc.h"
#include "fem_loader.h"
#include "fem_loader.h"
#include "graphics_data.h"
#include "ipc_solver.h"
#include "mesh_binder.h"
#include "opengl_context.h"
#include "scalars_math.h"
#include "simulation_interaction.h"
#include "user_input.h"
#include <memory>
#include <vector>



SimulationContainer::SimulationContainer(Application* app) : OpenglContext(app){
    
    solver = std::make_unique<IpcSolver>(this);
    meshBinder = std::make_unique<MeshBinder>(solver.get());
    femLoader = std::make_unique<FemLoader>(solver.get());
    simInteraction = std::make_unique<SimulationInteration>(solver.get());
    
}

SimulationContainer::~SimulationContainer(){

}

// -1 for infinite
int maxSteps = -1;

void SimulationContainer::NextFrame(SimulationSettings& stepSettings, const UserInput* userInput){
    frameNumber++;

    if(frameNumber == maxSteps) {
        std::cout << "Processing last frame" << std::endl;
    }

    if(frameNumber > maxSteps && maxSteps > 0){
        
        return;
    }

    simInteraction->Interact(userInput, &debugGraphics);

    ActivateContext guard(this);
    solver->Integrate(stepSettings, &debugGraphics);

    debugGraphics.Add(Graphics::Box(stepSettings.bounds.min, stepSettings.bounds.max, Colors::Gray));
    
}


GraphicsData SimulationContainer::GetGraphicsData(){
    GraphicsData simulationVisuals = GraphicsData::Empty;

    solver->GetPositions(outPositions);

    bool showEdges = true;
    if(showEdges){
        std::vector<edge> edges;
        solver->bufferManager->getData(solver->EDGES, edges);

        for(const edge& e : edges){
            debugGraphics.addLine(outPositions[e.a], outPositions[e.b], Colors::White);
        }
    }

    if(debugGraphics.hasData()){
        simulationVisuals.Add(debugGraphics);
        //std::cout << "debug data is not cleared" << std::endl;
        if(frameNumber < maxSteps || maxSteps < 0){
            debugGraphics.dropData();
        }
    }

    // std::cout << "positions:" << outPositions.size() << std::endl;

    for(const bodyid& bodyid : solver->GetLoadedBodies()){
        meshBinder->Deform(bodyid, outPositions, &simulationVisuals);
    }

    return simulationVisuals;
}