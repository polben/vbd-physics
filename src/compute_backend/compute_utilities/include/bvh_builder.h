#pragma once

#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include <vector>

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

    daabb BuildEdgeBvh(const std::string& positions, const std::string& edges, double barrierEpsilon, GraphicsData* debugData = nullptr, double* elapsed = nullptr);
    void UpdateEnlargeEdge(const std::string& positions, const std::string& displacements, const std::string& edges, double barrierEpsilon, GraphicsData* debugData = nullptr);
    static void TestEdgeBvh(
        ComputeDispatcher* dispatcher,
        int numEdges,
        const std::string& EDGE_TREE_NODES,
        const std::string& EDGE_TREE_DABS,
        const std::string& EDGE_AABB,
        const std::string& EDGES,
        const std::string& POSITIONS,
        double dabPadding,
        BvhBuilder* bvhBuilder
    );

    [[nodiscard]]
    const std::string& GetEdgeTreeDABs(){
        return EDGE_TREE_DABS;
    }

    [[nodiscard]]
    const std::string& GetEdgeTreeNodes(){
        return EDGE_TREE_NODES;
    }

    [[nodiscard]]
    const std::string& GetEdgeDabs(){
        return EDGE_AABB;
    }

    [[nodiscard]]
    const std::string& GetEdgeIndices(){
        return EDGE_INDEXES;
    }


private:
    
    ComputeDispatcher* dispatcher;
    ComputeBufferManager* bufferManager;

    std::string EDGE_AABB = "edgeAABBs";
    std::string EDGE_INDEXES = "edgeIndices";
    std::string EDGE_MORTON_CODES = "edgeMortons";

    std::string EDGE_TREE_NODES = "edgeTreeNodes";
    std::string EDGE_TREE_ATOMICS = "edgeTreeAtomics";
    std::string EDGE_TREE_DABS = "edgeTreeDabs";


};