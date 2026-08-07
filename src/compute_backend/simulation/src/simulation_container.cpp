#include "simulation_container.h"
#include "app.h"
#include "compute_buffer_manager.h"
#include "fem_loader.h"
#include "fem_loader.h"
#include "graphics_data.h"
#include "ipc_solver.h"
#include "mesh_binder.h"
#include "opengl_context.h"
#include "scalars_math.h"
#include <memory>
#include <vector>



SimulationContainer::SimulationContainer(Application* app) : OpenglContext(app){
    
    bufferManager = std::make_unique<ComputeBufferManager>(this);
    meshBinder = std::make_unique<MeshBinder>(this);
    femLoader = std::make_unique<FemLoader>(this);
    solver = std::make_unique<IpcSolver>(this);

    bufferManager->addBuffer(std::string(POSITION_BUFFER));
    bufferManager->addBuffer(std::string(VELOCITY_BUFFER));
    bufferManager->addBuffer(std::string(INFO_BUFFER));
    bufferManager->addBuffer(std::string(DISTANCE_BUFFER));
    bufferManager->addBuffer(std::string(GRADIENT_BUFFER));
}

SimulationContainer::~SimulationContainer(){

}

void SimulationContainer::NextFrame(SimulationSettings& stepSettings){
    frameNumber++;

    solver->Integrate(stepSettings);

    


}


GraphicsData SimulationContainer::GetGraphicsData(){
    GraphicsData simulationVisuals = GraphicsData::Empty;

    const std::vector<float3>& positions = GetPositions();
    for(int i = 0; i < positions.size(); i++){
        simulationVisuals.addCircle(positions[i], 0.1);
    }

    for(const bodyid& bodyid : GetLoadedBodies()){
        meshBinder->Deform(bodyid, positions, &simulationVisuals);
    }

    return simulationVisuals;
}

std::vector<float3> SimulationContainer::GetPositions(){

    std::vector<float3> positions;
    bufferManager->getData(std::string(POSITION_BUFFER), positions);
    return positions;

}

std::vector<float3> SimulationContainer::GetGradients(){

    std::vector<float3> gradients;
    bufferManager->getData(std::string(GRADIENT_BUFFER), gradients);
    return gradients;

}

std::vector<distanceconstraint> SimulationContainer::GetEdges(){

    std::vector<distanceconstraint> edges;
    bufferManager->getData(std::string(DISTANCE_BUFFER), edges);
    return edges;

}

std::vector<particleinfo> SimulationContainer::GetInfos(){

    std::vector<particleinfo> infos;
    bufferManager->getData(std::string(INFO_BUFFER), infos);
    return infos;

}