#include "simulation_container.h"
#include "activate_context.h"
#include "app.h"
#include "compute_buffer_manager.h"
#include "gipc.h"
#include "fem_loader.h"
#include "fem_loader.h"
#include "graphics_data.h"
#include "mesh_binder.h"
#include "opengl_context.h"
#include <memory>



SimulationContainer::SimulationContainer(Application* app) : OpenglContext(app){
    
    solver = std::make_unique<GIPC>(this);
    meshBinder = std::make_unique<MeshBinder>(solver.get());
    femLoader = std::make_unique<FemLoader>(solver.get());
    
}

SimulationContainer::~SimulationContainer(){

}

bool stepOnce = false;
bool stepped = false;

void SimulationContainer::NextFrame(SimulationSettings& stepSettings){
    frameNumber++;

    if(stepOnce && stepped){
        return;
    }

    stepped = true;

    ActivateContext guard(this);
    solver->Integrate(stepSettings, &debugGraphics);

    
}


GraphicsData SimulationContainer::GetGraphicsData(){
    GraphicsData simulationVisuals = GraphicsData::Empty;

    if(debugGraphics.hasData()){
        simulationVisuals.Add(debugGraphics);
        std::cout << "debug data is not cleared" << std::endl;
        //debugGraphics.dropData();
    }

    solver->GetPositions(outPositions);
    // std::cout << "positions:" << outPositions.size() << std::endl;

    for(const bodyid& bodyid : solver->GetLoadedBodies()){
        meshBinder->Deform(bodyid, outPositions, &simulationVisuals);
    }

    return simulationVisuals;
}