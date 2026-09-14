#pragma once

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

    void AddBody(const bodyid& bodyId, 
        const std::vector<float3> positions, const std::vector<float3> velocities,
        const std::vector<distanceconstraint>& springs, const std::vector<int>& tetras,
        const std::vector<triangle>& triangleIndices, const std::vector<edge>& edges,
        const std::vector<particleinfo>& positionInfos);

    const std::vector<bodyid>& GetLoadedBodies() const;
    int NumVertices() const;
    int NumDistances() const;
    int NumTetras() const;
    int NumTriangles() const;
    int NumEdges() const;

    void GetPositions(std::vector<float3>& outPositions);
public:

    std::string POSITION = "position";
    std::string VELOCITY = "velocity";
    std::string INFO = "info";

    std::string DISTANCE = "distance";
    std::string TETRAS = "tetras";

    std::string TRIANGLES = "triangles";
    std::string EDGES = "edges";

    std::unique_ptr<ComputeBufferManager> bufferManager;

protected:
    OpenglContext* computeContext;

private:
    std::vector<bodyid> loadedBodies;
};