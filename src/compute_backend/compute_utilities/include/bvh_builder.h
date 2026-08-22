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

struct treenode{
    int parent;
    int left;
    int right;
    int objectIndex;
};

class BvhBuilder{
public:
    BvhBuilder(ComputeDispatcher* dispatcher);

    [[nodiscard]]
    bool BuildEdgeBvh(const std::string& positions, const std::string& edges, GraphicsData* debugData = nullptr, double* elapsed = nullptr);
private:
    double daabbPadding = 0.001;
    
    ComputeDispatcher* dispatcher;
    ComputeBufferManager* bufferManager;

    std::string EDGE_AABB = "edgeAABBs";
    std::string EDGE_INDEXES = "edgeIndices";
    std::string EDGE_MORTON_CODES = "edgeMortons";

    std::string EDGE_TREE_NODES = "edgeTreeNodes";
    std::string EDGE_TREE_ATOMICS = "edgeTreeAtomics";
    std::string EDGE_TREE_DABS = "edgeTreeDabs";


};