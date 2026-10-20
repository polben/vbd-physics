#include "solver_base.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "double_math.h"
#include "logging.h"
#include "opengl_context.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include <memory>
#include <vector>

SolverBase::SolverBase(OpenglContext* computeContext){
    this->computeContext = computeContext;

    bufferManager = std::make_unique<ComputeBufferManager>(computeContext);
    dispatcher = std::make_unique<ComputeDispatcher>(computeContext, bufferManager.get());
    
    bufferManager->addBuffer(POSITION);
    bufferManager->addBuffer(VELOCITY);
    bufferManager->addBuffer(DISTANCE);
    bufferManager->addBuffer(TETRAS);
    bufferManager->addBuffer(TRIANGLES);
    bufferManager->addBuffer(EDGES);
    bufferManager->addBuffer(INFO);
    bufferManager->addBuffer(GRAB_CONSTRAINTS);
}


void SolverBase::AddBody(
    const bodyid& bodyId, const std::vector<float3> positions,
    const std::vector<float3> velocities, const std::vector<distanceconstraint>& distances, 
    const std::vector<tetrahedron>& tetras, const std::vector<triangle>& triangles, 
    const std::vector<edge>& edges, const std::vector<particleinfo>& positionInfos)
{
    if(positions.empty()){
        std::cerr << "Cannot upload body with no positions" << std::endl;
        return;
    }

    if(velocities.size() != positions.size()){
        std::cerr << "Position velocity mismatch" << std::endl;
        return;
    }

    std::vector<dvec3> positionDouble(positions.size());
    std::vector<dvec3> velocityDouble(positions.size());
    for(int i = 0; i < positions.size(); i++){
        positionDouble[i] = dvec3(positions[i].x, positions[i].y, positions[i].z);
        velocityDouble[i] = dvec3(velocities[i].x, velocities[i].y, velocities[i].z);
    }

    bufferManager->AppendData(POSITION, positionDouble);
    bufferManager->AppendData(VELOCITY, velocityDouble);
    bufferManager->AppendData(INFO, positionInfos);

    bufferManager->AppendData(DISTANCE, distances);
    bufferManager->AppendData(TRIANGLES, triangles);
    bufferManager->AppendData(EDGES, edges);

    LOG_INFO() << "FOUND: " << tetras.size() << " TETRAHEDRONS";
    bufferManager->AppendData(TETRAS, tetras);

    bool error = false;
    for(const edge& e : edges){
        if(e.a < 0 || e.a >= NumVertices() || e.b < 0 || e.b >= NumVertices()){
            std::cerr << "edge indexing is invalid solver!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
            error = true;
        }
    }

    if(error){
        std::cerr << "edge indexing is invalid solver!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
        return;
    }else{
        std::cout << "edges valdiated\n";
    }

    loadedBodies.push_back(bodyId);
    // tetras, edges, triangles are unused for now

    std::cout << "Distances: " << NumDistances() << std::endl;
        
}

void SolverBase::GetPositions(std::vector<float3>& outPositions){
    std::vector<dvec3> positionDouble;
    bufferManager->getData(POSITION, positionDouble);
    outPositions.resize(positionDouble.size());
    for(int i = 0; i < positionDouble.size(); i++){
        outPositions[i] = float3(positionDouble[i].x, positionDouble[i].y, positionDouble[i].z);
    }
}

void SolverBase::GrabTetrahedron(std::vector<tetrahedron>& outTetras){
    bufferManager->getData(TETRAS, outTetras);
}

void SolverBase::GetPositions(std::vector<dvec3>& outPositions){
    bufferManager->getData(POSITION, outPositions);
}

void SolverBase::GetInfos(std::vector<particleinfo>& outInfos){
    bufferManager->getData(INFO, outInfos);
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
int SolverBase::NumEdges() const{
    return bufferManager->NumElements(EDGES);
};

void SolverBase::SetPositions(const std::vector<int>& positionIndices, const std::vector<dvec3>& positions){
    
}

std::vector<spring> SolverBase::GrabSprings() const {
    std::vector<spring> springs;
    BufferManager()->getData(DISTANCE, springs);
    return springs;
}
