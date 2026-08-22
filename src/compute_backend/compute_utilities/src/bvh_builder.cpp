#include "bvh_builder.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "graphics_data.h"
#include <iostream>
#include <vector>

BvhBuilder::BvhBuilder(ComputeDispatcher* dispatcher){
    this->dispatcher = dispatcher;
    this->bufferManager = dispatcher->GetBufferManager();
}

bool BvhBuilder::BuildEdgeBvh(const std::string& positions, const std::string& edges, GraphicsData* debugData, double* elapsed){
    int numEdges = bufferManager->NumElements(edges);
    if(numEdges <= 0){
        std::cerr << "no edges provided" << std::endl;
        return false;
    }

    ComputeUtilities::ensureBuffer<unsigned int>(EDGE_INDEXES, numEdges, bufferManager);
    ComputeUtilities::ensureBuffer<unsigned int>(EDGE_MORTON_CODES, numEdges, bufferManager);
    ComputeUtilities::ensureBuffer<daabb>(EDGE_AABB, numEdges, bufferManager);

    auto start = std::chrono::high_resolution_clock::now();


    DispatchConfig initBvhConfig(numEdges);
    initBvhConfig.Buffer(positions);
    initBvhConfig.Buffer(edges);

    initBvhConfig.Buffer(EDGE_INDEXES);
    initBvhConfig.Buffer(EDGE_AABB);

    initBvhConfig.Uniform("numEdges", numEdges);
    initBvhConfig.Uniform("daabbPadding", daabbPadding);
    dispatcher->Dispatch("init_edge_bvh.comp", initBvhConfig);

    daabb dabUnions = ComputeUtilities::MaxDAABBReduction(dispatcher, numEdges, EDGE_AABB);

    DispatchConfig mortonConfig(numEdges);
    mortonConfig.Buffer(EDGE_AABB);
    mortonConfig.Buffer(EDGE_MORTON_CODES);

    mortonConfig.Uniform("numElements", numEdges);
    mortonConfig.Uniform("minDab", dabUnions.min);
    mortonConfig.Uniform("maxDab", dabUnions.max);

    dispatcher->Dispatch("morton_codes.comp", mortonConfig);

    ComputeUtilities::Radix(EDGE_MORTON_CODES, EDGE_INDEXES, dispatcher, numEdges);


    const int totalNodes = numEdges * 2 - 1;
    const int leafStart = numEdges - 1;
    const int numLeafs = numEdges; // [n-1, ..., 2n-1] are leaf nodes
    const int numInternals = numEdges - 1; // [0 .. n - 2] inernal nodes 
    

    // init tree
    ComputeUtilities::ensureBuffer<treenode>(EDGE_TREE_NODES, totalNodes, bufferManager);
    ComputeUtilities::ensureBuffer<unsigned int>(EDGE_TREE_ATOMICS, totalNodes, bufferManager);

    DispatchConfig initTreeConfig(totalNodes);
    initTreeConfig.Buffer(EDGE_TREE_NODES);
    initTreeConfig.Buffer(EDGE_TREE_ATOMICS);
    initTreeConfig.Buffer(EDGE_INDEXES);

    initTreeConfig.Uniform("totalNodes", (unsigned int)totalNodes);
    initTreeConfig.Uniform("leafStart", (unsigned int)leafStart);
    dispatcher->Dispatch("init_bvh.comp", initTreeConfig);
    


    // inernal nodes (1 thread per internal node)
    DispatchConfig buildNodesConfig(numInternals);
    buildNodesConfig.Buffer(EDGE_MORTON_CODES);
    buildNodesConfig.Buffer(EDGE_TREE_NODES);

    buildNodesConfig.Uniform("numInternals", (unsigned int)numInternals);
    buildNodesConfig.Uniform("numLeafs", (unsigned int)numLeafs);
    dispatcher->Dispatch("build_tree_nodes.comp", buildNodesConfig);



    // parent hierarchy
    DispatchConfig hierarchyConfig(totalNodes);
    hierarchyConfig.Buffer(EDGE_TREE_NODES);

    hierarchyConfig.Uniform("totalNodes", (unsigned int)totalNodes);
    dispatcher->Dispatch("connect_tree_nodes.comp", hierarchyConfig);

    

    // bound propagation (1 thread per leaf)
    ComputeUtilities::ensureBuffer<daabb>(EDGE_TREE_DABS, totalNodes, bufferManager);
    
    DispatchConfig growNodesConfig(numLeafs);
    growNodesConfig.Buffer(EDGE_TREE_NODES);
    growNodesConfig.Buffer(EDGE_TREE_ATOMICS);
    growNodesConfig.Buffer(EDGE_AABB);
    growNodesConfig.Buffer(EDGE_TREE_DABS);

    growNodesConfig.Uniform("numLeafs", (unsigned int)numLeafs);
    growNodesConfig.Uniform("leafStart", (unsigned int)leafStart);
    dispatcher->Dispatch("grow_tree_nodes.comp", growNodesConfig);
    
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> e = end - start;

    if(elapsed){
        *elapsed = e.count();
    }

    if(debugData){
        std::vector<daabb> treeDabs;
        bufferManager->getData(EDGE_TREE_DABS, treeDabs);

        for(const daabb& dab : treeDabs){

            aabb box;
            box.min = float3(dab.min.x, dab.min.y,dab.min.z);
            box.max = float3(dab.max.x, dab.max.y,dab.max.z);
            debugData->Add(Graphics::Box(box));
        }
    }
    
    return true;
}