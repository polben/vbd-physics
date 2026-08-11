#include "simulation_container.h"
#include "activate_context.h"
#include "app.h"
#include "compute_buffer_manager.h"
#include "cpu_icp.h"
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

}

SimulationContainer::~SimulationContainer(){

}

void SimulationContainer::NextFrame(SimulationSettings& stepSettings){
    frameNumber++;

    ActivateContext guard(this);
    
    solver->Integrate(stepSettings);

    


}


GraphicsData SimulationContainer::GetGraphicsData(){
    GraphicsData simulationVisuals = GraphicsData::Empty;

    if(debugGraphics.hasData()){
        simulationVisuals.Add(debugGraphics);
        debugGraphics.dropData();
    }

    /*const std::vector<float3>& positions = GetPositions();
    for(int i = 0; i < positions.size(); i++){
        simulationVisuals.addCircle(positions[i], 0.1);
    }*/

    for(const bodyid& bodyid : GetLoadedBodies()){
        meshBinder->Deform(bodyid, positions, &simulationVisuals);
    }

    return simulationVisuals;
}

const std::vector<float3>& SimulationContainer::GetPositions() const{
    return positions;
}
const std::vector<float3>& SimulationContainer::GetVelocities(){
    return velocities;
}
const std::vector<distanceconstraint>& SimulationContainer::GetEdges(){
    return edges;
}
const std::vector<particleinfo>& SimulationContainer::GetInfos(){
    return infos;
}

void SimulationContainer::AppendPositions(std::vector<float3>& newPositions){
    positions.insert(positions.end(), newPositions.begin(), newPositions.end());
}
void SimulationContainer::AppendVelocities(std::vector<float3>& newVelocities){
    velocities.insert(velocities.end(), newVelocities.begin(), newVelocities.end());
}
void SimulationContainer::AppendEdges(std::vector<distanceconstraint>& newEdges){
    edges.insert(edges.end(), newEdges.begin(), newEdges.end());
}
void SimulationContainer::AppendInfos(std::vector<particleinfo>& newInfos){
    infos.insert(infos.end(), newInfos.begin(), newInfos.end());
}

void SimulationContainer::SetPositions(std::vector<float3>& newPositions){
    positions = newPositions;
}
void SimulationContainer::SetVelocities(std::vector<float3>& newVelocities){
    velocities = newVelocities;
}
void SimulationContainer::SetEdges(std::vector<distanceconstraint>& newEdges){
    edges = newEdges;
}
void SimulationContainer::SetInfos(std::vector<particleinfo>& newInfos){
    infos = newInfos;
}

std::vector<float3>& SimulationContainer::WritablePositions(){
    return positions;
}
std::vector<float3>& SimulationContainer::WritableVelocities(){
    return velocities;
}