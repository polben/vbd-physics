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

static daabb UnionDAABB(const daabb& a, const daabb& b)
{
    daabb result;

    result.min.x = std::min(a.min.x, b.min.x);
    result.min.y = std::min(a.min.y, b.min.y);
    result.min.z = std::min(a.min.z, b.min.z);

    result.max.x = std::max(a.max.x, b.max.x);
    result.max.y = std::max(a.max.y, b.max.y);
    result.max.z = std::max(a.max.z, b.max.z);

    return result;
}

void BvhBuilder::UpdateEnlargeEdge(const std::string& positions, const std::string& displacements, const std::string& edges, GraphicsData* debugData){
    int numEdges = bufferManager->NumElements(edges);
    if(numEdges <= 0){
        std::cerr << "no edges provided" << std::endl;
        return;
    }

    const int totalNodes = numEdges * 2 - 1;
    const int leafStart = numEdges - 1;
    const int numLeafs = numEdges; // [n-1, ..., 2n-1] are leaf nodes
    const int numInternals = numEdges - 1; // [0 .. n - 2] inernal nodes 


    DispatchConfig updateEnlargeLeafsConfig(numEdges);
    updateEnlargeLeafsConfig.Buffer(positions);
    updateEnlargeLeafsConfig.Buffer(displacements);
    updateEnlargeLeafsConfig.Buffer(edges);
    updateEnlargeLeafsConfig.Buffer(EDGE_AABB);
    updateEnlargeLeafsConfig.Buffer(EDGE_TREE_ATOMICS); // sneak this in

    updateEnlargeLeafsConfig.Uniform("numEdges", (unsigned int)numEdges);
    updateEnlargeLeafsConfig.Uniform("dabPadding", (double)daabbPadding);
    updateEnlargeLeafsConfig.Uniform("leafStart", (unsigned int)leafStart);

    dispatcher->Dispatch("update_enlarge_leafs.comp", updateEnlargeLeafsConfig);

    if(debugData){
        std::vector<daabb> edgeDABs;

        bufferManager->getData(EDGE_AABB, edgeDABs);


        for(int i = 0; i < numEdges; i++){
            daabb dab = edgeDABs[i];
            debugData->Add(Graphics::Box(dab.min, dab.max, double3(1,0,0)));
        }

    }

    ComputeUtilities::ensureBuffer<daabb>(EDGE_TREE_DABS, totalNodes, bufferManager);
    
    DispatchConfig growNodesConfig(numLeafs);
    growNodesConfig.Buffer(EDGE_TREE_NODES);
    growNodesConfig.Buffer(EDGE_TREE_ATOMICS);
    growNodesConfig.Buffer(EDGE_AABB);
    growNodesConfig.Buffer(EDGE_TREE_DABS);

    growNodesConfig.Uniform("numLeafs", (unsigned int)numLeafs);
    growNodesConfig.Uniform("leafStart", (unsigned int)leafStart);
    dispatcher->Dispatch("grow_tree_nodes.comp", growNodesConfig);

    if(debugData){
        std::vector<daabb> treeDabs;

        bufferManager->getData(EDGE_TREE_DABS, treeDabs);


        for(int i = leafStart; i < totalNodes; i++){
            daabb dab = treeDabs[i];
            //debugData->Add(Graphics::Box(dab.min, dab.max, double3(1,1,1)));
        }

    }

    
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
        static int buildNumber = 0;

        buildNumber++;

        std::vector<daabb> treeDabs;
        std::vector<treenode> treeNodes;

        bufferManager->getData(EDGE_TREE_DABS, treeDabs);
        bufferManager->getData(EDGE_TREE_NODES, treeNodes);

        bool showLeafs = false;
        bool showTraverse = true;

        if(showLeafs){
            for(int i = leafStart; i < totalNodes; i++){
                daabb dab = treeDabs[i];
                debugData->Add(Graphics::Box(dab.min, dab.max));
            }
        }

        if(showTraverse){
            int nodeIdx = leafStart;
            static int called = 0;
            called++;


            static int drawn = 0;

            

            nodeIdx = std::min(std::max(leafStart, nodeIdx), totalNodes - 1);

            int iter = 0;
            do{
                iter++;

                daabb dab = treeDabs[nodeIdx];
                if(iter == 1){
                    debugData->Add(Graphics::Box(dab.min, dab.max, double3(1,0,0)));
                }else if (iter == drawn){
                    debugData->Add(Graphics::Box(dab.min, dab.max, double3(0,1,0)));
                }else{
                    //debugData->Add(Graphics::Box(dab.min, dab.max, double3(1,1,1)));

                }

                

                treenode node = treeNodes[nodeIdx]; // leaf
                nodeIdx = node.parent;
            }while(nodeIdx != -1 && iter < 100);

            if(called % 120 == 0){
                drawn ++;
            }

            if(drawn > iter){
                drawn = 0;
            }

            if(iter > 80){
                std::cerr << "thats a pretty long tree" << std::endl;
            }
        }
    }
    
    return true;
}