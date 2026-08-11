#include "solver_base.h"
#include "compute_buffer_manager.h"
#include "opengl_context.h"
#include "simulation_container.h"
#include <memory>

SolverBase::SolverBase(OpenglContext* computeContext){
    this->computeContext = computeContext;

    bufferManager = std::make_unique<ComputeBufferManager>(computeContext);

    bufferManager->addBuffer(POSITION);
    bufferManager->addBuffer(VELOCITY);
    bufferManager->addBuffer(DISTANCE);
    bufferManager->addBuffer(TETRAS);
    bufferManager->addBuffer(TRIANGLES);
    bufferManager->addBuffer(EDGES);
    bufferManager->addBuffer(INFO);
}


void SolverBase::AddBody(
    const bodyid& bodyId, const std::vector<float3> positions,
    const std::vector<float3> velocities, const std::vector<distanceconstraint>& distances, 
    const std::vector<int>& tetras, const std::vector<int>& triangleIndices, 
    const std::vector<int>& edgeIndices, const std::vector<particleinfo>& positionInfos)
{
    if(positions.empty()){
        std::cerr << "Cannot upload body with no positions" << std::endl;
        return;
    }

    if(velocities.size() != positions.size()){
        std::cerr << "Position velocity mismatch" << std::endl;
        return;
    }

    bufferManager->AppendData(POSITION, positions);
    bufferManager->AppendData(VELOCITY, velocities);
    bufferManager->AppendData(INFO, positionInfos);

    bufferManager->AppendData(DISTANCE, distances);


    loadedBodies.push_back(bodyId);
    // tetras, edges, triangles are unused for now

    std::cout << "Distances: " << NumDistances() << std::endl;
        
}

void SolverBase::GetPositions(std::vector<float3>& outPositions){
    bufferManager->getData(POSITION, outPositions);
}


const std::vector<bodyid>& SolverBase::GetLoadedBodies() const{
    return loadedBodies;
};

int SolverBase::NumVertices() const{
    return bufferManager->NumElements(POSITION);
};
int SolverBase::NumDistances() const{
    return bufferManager->NumElements(DISTANCE);
};
int SolverBase::NumTetras() const{ // 0
    return bufferManager->NumElements(TETRAS);
};
int SolverBase::NumTriangles() const{ // 0
    return bufferManager->NumElements(TRIANGLES);
};
/*int SolverBase::NumEdges() const{ // 0
    return bufferManager->NumElements(EDGES);
};*/