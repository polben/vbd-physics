#pragma once

#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "double_math.h"
#include "graphics_data.h"
#include "opengl_context.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include "simulation_settings.h"
#include <string>
#include <vector>

class SolverBase{

public:

    SolverBase(OpenglContext* computeContext);
    virtual void Integrate(SimulationSettings& stepSettings, GraphicsData* debugGraphics = nullptr) = 0;
    virtual ~SolverBase() = default;
    virtual std::vector<dvec3> GrabNodes() const = 0;
    std::vector<spring> GrabSprings() const;

    void AddBody(const bodyid& bodyId, 
        const std::vector<float3> positions, const std::vector<float3> velocities,
        const std::vector<distanceconstraint>& springs, const std::vector<tetrahedron>& tetras,
        const std::vector<triangle>& triangleIndices, const std::vector<edge>& edges,
        const std::vector<particleinfo>& positionInfos);

    const std::vector<bodyid>& GetLoadedBodies() const;
    int NumVertices() const;
    int NumDistances() const;
    int NumTetras() const;
    int NumTriangles() const;
    int NumEdges() const;

    void GetPositions(std::vector<float3>& outPositions);
    void GetPositions(std::vector<dvec3>& outPositions);
    void GetInfos(std::vector<particleinfo>& outInfos);
    void GrabTetrahedron(std::vector<tetrahedron>& outTetras);

    const std::string& GrabConstraintsBuffer() const{
        return GRAB_CONSTRAINTS;
    }


    void SetPositions(const std::vector<int>& positionIndices, const std::vector<dvec3>& positions);
    ComputeBufferManager* BufferManager() const { return bufferManager.get(); }
    ComputeDispatcher* Dispatcher(){ return dispatcher.get(); }

    void loadTetMesh(const std::string& meshName,
        const bodyid& bodyId,
        float3 position,
        quaternion rotation = quaternion::identity()
    );

public:

    std::string POSITION = "position";
    std::string VELOCITY = "velocity";
    std::string INFO = "info";

    std::string DISTANCE = "distance";
    std::string TETRAS = "tetras";

    std::string TRIANGLES = "triangles";
    std::string EDGES = "edges";

    std::string GRAB_CONSTRAINTS = "solverBaseGrabConstraints";


    std::unique_ptr<ComputeBufferManager> bufferManager;
    std::unique_ptr<ComputeDispatcher> dispatcher;

protected:
    OpenglContext* computeContext;

private:
    std::vector<bodyid> loadedBodies;
};