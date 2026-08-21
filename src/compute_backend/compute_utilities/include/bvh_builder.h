#pragma once

#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "graphics_data.h"
#include "scalars_math.h"

struct daabb{
    public:
        double3 min;
        double3 max;
};


class BvhBuilder{
public:
    BvhBuilder(ComputeDispatcher* dispatcher);

    [[nodiscard]]
    bool BuildEdgeBvh(const std::string& positions, const std::string& edges, GraphicsData* debugData = nullptr);
private:
    double daabbPadding = 0.001;
    
    ComputeDispatcher* dispatcher;
    ComputeBufferManager* bufferManager;

    std::string EDGE_AABB = "edgeAABBs";
    std::string EDGE_INDEXES = "edgeIndices";
    std::string EDGE_MORTON_CODES = "edgeMortons";

};