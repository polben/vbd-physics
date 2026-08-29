#include "bvh_builder.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "graphics_data.h"
#include "scalars_math.h"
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

void BvhBuilder::UpdateEnlargeEdge(const std::string& positions, const std::string& displacements, const std::string& edges, double dabPadding, GraphicsData* debugData){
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
    updateEnlargeLeafsConfig.Uniform("dabPadding", (double)dabPadding);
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
    growNodesConfig.Buffer(EDGE_INDEXES);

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

bool BvhBuilder::BuildEdgeBvh(const std::string& positions, const std::string& edges, double dabPadding, GraphicsData* debugData, double* elapsed){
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
    initBvhConfig.Uniform("daabbPadding", dabPadding);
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
    std::vector<unsigned int> edgeIndices;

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
    growNodesConfig.Buffer(EDGE_INDEXES);


    growNodesConfig.Uniform("numLeafs", (unsigned int)numLeafs);
    growNodesConfig.Uniform("leafStart", (unsigned int)leafStart);
    dispatcher->Dispatch("grow_tree_nodes.comp", growNodesConfig);
    


    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> e = end - start;

    //TestEdgeBvh(numEdges, positions, edges, dabPadding, debugData);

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

        bool showLeafs = true;
        bool showTraverse = false;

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

bool error = false;

daabb EdgeDab(edge e, const std::vector<double3>& positions, double padding){
    double3 posA = positions[e.a];
    double3 posB = positions[e.b];

    double3 minPos;
    minPos.x = std::min(posA.x - padding, posB.x - padding);
    minPos.y = std::min(posA.y - padding, posB.y - padding);
    minPos.z = std::min(posA.z - padding, posB.z - padding);
    double3 maxPos;
    maxPos.x = std::max(posA.x + padding, posB.x + padding);
    maxPos.y = std::max(posA.y + padding, posB.y + padding);
    maxPos.z = std::max(posA.z + padding, posB.z + padding);

    daabb dab;
    dab.min = minPos;
    dab.max = maxPos;
    return dab;
}

bool dabIntersects(daabb a, daabb b)
{
    return
        a.min.x <= b.max.x &&
        a.max.x >= b.min.x &&
        a.min.y <= b.max.y &&
        a.max.y >= b.min.y &&
        a.min.z <= b.max.z &&
        a.max.z >= b.min.z;
}

static bool dabContains(const daabb& outer, const daabb& inner)
{
    return
        outer.min.x <= inner.min.x &&
        outer.min.y <= inner.min.y &&
        outer.min.z <= inner.min.z &&
        outer.max.x >= inner.max.x &&
        outer.max.y >= inner.max.y &&
        outer.max.z >= inner.max.z;
}

static bool dabEqual(const daabb& a, const daabb& b, double eps = 1e-12)
{
    return
        std::abs(a.min.x - b.min.x) <= eps &&
        std::abs(a.min.y - b.min.y) <= eps &&
        std::abs(a.min.z - b.min.z) <= eps &&
        std::abs(a.max.x - b.max.x) <= eps &&
        std::abs(a.max.y - b.max.y) <= eps &&
        std::abs(a.max.z - b.max.z) <= eps;
}

static void printDab(const std::string& name, const daabb& dab)
{
    std::cout
        << name << "\n"
        << "  min: "
        << dab.min.x << ", "
        << dab.min.y << ", "
        << dab.min.z << "\n"
        << "  max: "
        << dab.max.x << ", "
        << dab.max.y << ", "
        << dab.max.z << "\n";
}


void BvhBuilder::TestEdgeBvh(int numEdges, const std::string& _positions, const std::string& _edges, double dabPadding, GraphicsData* debugData){
    const int totalNodes = numEdges * 2 - 1;
    const int leafStart = numEdges - 1;
    const int numLeafs = numEdges; // [n-1, ..., 2n-1] are leaf nodes
    const int numInternals = numEdges - 1; // [0 .. n - 2] inernal nodes 

    std::cout << "INPUT EDGES COUNT:" << numEdges << std::endl;

    std::vector<treenode> treeNodes;
    bufferManager->getData(EDGE_TREE_NODES, treeNodes);

    std::vector<daabb> treeDabs;
    bufferManager->getData(EDGE_TREE_DABS, treeDabs);

    std::vector<daabb> edgeDabs;
    bufferManager->getData(EDGE_AABB, edgeDabs);

    std::vector<edge> edges;
    bufferManager->getData(_edges, edges);

    std::vector<double3> positions;
    bufferManager->getData(_positions, positions);


    if(edges.size() != numEdges){
        std::cerr << "num edges dont match" << std::endl;
        std::cerr << "numEdges=" << numEdges << " edges.size()=" << edges.size() << std::endl;
        error = true;
    }

    if(treeNodes.size() != totalNodes){
        std::cerr << "bvh total node size dont match" << std::endl;
        error = true;
    }

    if(edgeDabs.size() != numEdges){
        std::cerr << "edge dabs size should match num edges" << std::endl;
        error = true;
    }

    if(treeDabs.size() != treeNodes.size() || treeDabs.size() != totalNodes){
        std::cerr << "treeDabs size dont match" << std::endl;
        error = true;
    }

    const std::string intBuffer = "intBufferHelper";
    ComputeUtilities::ensureBuffer<int>(intBuffer, numEdges, dispatcher->GetBufferManager());

    DispatchConfig eeBroadPhase(numEdges);
    eeBroadPhase.Buffer(_positions);
    eeBroadPhase.Buffer(_edges);
    eeBroadPhase.Buffer(EDGE_TREE_NODES);
    eeBroadPhase.Buffer(EDGE_TREE_DABS);
    eeBroadPhase.Buffer(intBuffer);

    eeBroadPhase.Uniform("numEdges", (unsigned int)numEdges);
    eeBroadPhase.Uniform("dabPadding", (double)dabPadding);

    dispatcher->Dispatch("test_ee_broadphase.comp", eeBroadPhase);

    std::vector<int> intHelperData;
    dispatcher->GetBufferManager()->getData(intBuffer, intHelperData);

    // print helper contents
    std::cout << "int helper gpu: "; for(int i = 0; i < numEdges; i++){ std::cout << intHelperData[i] << " ";}std::cout << std::endl;

    std::vector<int> intHelper2(numEdges);

    for(int edgeIndex = 0; edgeIndex < numEdges; edgeIndex++){
        edge e = edges[edgeIndex];
        daabb queryDab = EdgeDab(e, positions, dabPadding);

        for(int otherEdgeIndex = 0; otherEdgeIndex < numEdges; otherEdgeIndex++){
            edge oe = edges[otherEdgeIndex];
            daabb otherDab = EdgeDab(oe, positions, dabPadding);

            if(dabIntersects(queryDab, otherDab)){
                intHelper2[edgeIndex]++;
            }
        }

    }
    std::cout << "int helper cpu: "; for(int i = 0; i < numEdges; i++){ std::cout << intHelper2[i] << " ";}std::cout << std::endl;

    for(int i = 0; i < numEdges; i++){
        if(intHelper2[i] != intHelperData[i]){
            std::cerr << "output mismatch" << std::endl;
            break;
        }
    }


    if(error){
        std::cout << "ERROR OCCURED!!!!!!!!!!!!!!!!!!!" << std::endl;
    }
}