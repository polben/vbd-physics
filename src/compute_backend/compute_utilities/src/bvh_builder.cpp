#include "bvh_builder.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include <iostream>
#include <string>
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

void BvhBuilder::UpdateEnlargeEdge(const std::string& positions, const std::string& displacements, const std::string& edges, double barrierEpsilon, GraphicsData* debugData){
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
    updateEnlargeLeafsConfig.Uniform("numEdges", (unsigned int)numEdges);
    updateEnlargeLeafsConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);
    dispatcher->Dispatch("update_enlarge_leafs.comp", updateEnlargeLeafsConfig);

    DispatchConfig resetTreeConfig(numLeafs);
    resetTreeConfig.Buffer(EDGE_AABB);
    resetTreeConfig.Buffer(EDGE_INDEXES);
    resetTreeConfig.Buffer(EDGE_TREE_DABS);
    resetTreeConfig.Buffer(EDGE_TREE_ATOMICS);
    resetTreeConfig.Uniform("numLeafs", (unsigned int)numLeafs);
    resetTreeConfig.Uniform("leafStart", (unsigned int)leafStart);
    dispatcher->Dispatch("reset_bvh.comp", resetTreeConfig);

    DispatchConfig growNodesConfig(numLeafs);
    growNodesConfig.Buffer(EDGE_TREE_NODES);
    growNodesConfig.Buffer(EDGE_TREE_ATOMICS);
    growNodesConfig.Buffer(EDGE_AABB);
    growNodesConfig.Buffer(EDGE_TREE_DABS);
    growNodesConfig.Buffer(EDGE_INDEXES);
    growNodesConfig.Uniform("numLeafs", (unsigned int)numLeafs);
    growNodesConfig.Uniform("leafStart", (unsigned int)leafStart);
    dispatcher->Dispatch("grow_tree_nodes.comp", growNodesConfig);

}

void BvhBuilder::BuildEdgeBvh(const std::string& positions, const std::string& edges, double barrierEpsilon, GraphicsData* debugData, double* elapsed){
    int numEdges = bufferManager->NumElements(edges);
    if(numEdges <= 0){
        std::cerr << "no edges provided" << std::endl;
        return;
    }

    const int totalNodes = numEdges * 2 - 1;
    const int leafStart = numEdges - 1;
    const int numLeafs = numEdges; // [n-1, ..., 2n-1] are leaf nodes
    const int numInternals = numEdges - 1; // [0 .. n - 2] inernal nodes 


    ComputeUtilities::ensureBuffer<unsigned int>(EDGE_INDEXES, numEdges, bufferManager);
    ComputeUtilities::ensureBuffer<unsigned int>(EDGE_MORTON_CODES, numEdges, bufferManager);
    ComputeUtilities::ensureBuffer<daabb>(EDGE_AABB, numEdges, bufferManager);
    ComputeUtilities::ensureBuffer<treenode>(EDGE_TREE_NODES, totalNodes, bufferManager);
    ComputeUtilities::ensureBuffer<unsigned int>(EDGE_TREE_ATOMICS, totalNodes, bufferManager);
    ComputeUtilities::ensureBuffer<daabb>(EDGE_TREE_DABS, totalNodes, bufferManager);

    auto start = std::chrono::high_resolution_clock::now();


    DispatchConfig initBvhConfig(numEdges);
    initBvhConfig.Buffer(positions);
    initBvhConfig.Buffer(edges);
    initBvhConfig.Buffer(EDGE_INDEXES);
    initBvhConfig.Buffer(EDGE_AABB);
    initBvhConfig.Uniform("numEdges", numEdges);
    initBvhConfig.Uniform("barrierEpsilon", barrierEpsilon);
    dispatcher->Dispatch("init_edge_bvh.comp", initBvhConfig);

    daabb dabUnions = ComputeUtilities::MaxDAABBReduction(dispatcher, numEdges, EDGE_AABB);

    DispatchConfig mortonConfig(numEdges);
    mortonConfig.Buffer(EDGE_AABB);
    mortonConfig.Buffer(EDGE_MORTON_CODES);
    mortonConfig.Uniform("numElements", numEdges);
    mortonConfig.Uniform("minDab", dabUnions.min);
    mortonConfig.Uniform("maxDab", dabUnions.max);
    dispatcher->Dispatch("morton_codes.comp", mortonConfig);


    //ComputeUtilities::Radix(EDGE_MORTON_CODES, EDGE_INDEXES, dispatcher, numEdges);
    std::vector<unsigned int> mortonCodes;
    bufferManager->getData(EDGE_MORTON_CODES, mortonCodes);
    std::vector<unsigned int> edgeIndices;
    bufferManager->getData(EDGE_INDEXES, edgeIndices);
    std::vector<std::pair<unsigned int, unsigned int>> mortonPairs;
    mortonPairs.reserve(mortonCodes.size());
    for (size_t i = 0; i < mortonCodes.size(); ++i) {
        mortonPairs.emplace_back(mortonCodes[i], edgeIndices[i]);
    }
    std::stable_sort(
        mortonPairs.begin(),
        mortonPairs.end(),
        [](const auto& a, const auto& b) {
            return a.first < b.first;
        }
    );
    for (size_t i = 0; i < mortonPairs.size(); ++i) {
        mortonCodes[i] = mortonPairs[i].first;
        edgeIndices[i] = mortonPairs[i].second;
    }
    bufferManager->setData(EDGE_MORTON_CODES, mortonCodes);
    bufferManager->setData(EDGE_INDEXES, edgeIndices);

    // init tree
    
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

    // set tree bounds
    DispatchConfig resetTreeConfig(numLeafs);
    resetTreeConfig.Buffer(EDGE_AABB);
    resetTreeConfig.Buffer(EDGE_INDEXES);
    resetTreeConfig.Buffer(EDGE_TREE_DABS);
    resetTreeConfig.Buffer(EDGE_TREE_ATOMICS);
    resetTreeConfig.Uniform("numLeafs", (unsigned int)numLeafs);
    resetTreeConfig.Uniform("leafStart", (unsigned int)leafStart);
    dispatcher->Dispatch("reset_bvh.comp", resetTreeConfig);


    // bound propagation (1 thread per leaf)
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


    

    
    /*
    TestEdgeBvh(
        dispatcher,
        numEdges,
        EDGE_TREE_NODES,
        EDGE_TREE_DABS,
        EDGE_AABB,
        edges,
        positions,
        barrierEpsilon,
        this
    );
    */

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
    
    
}

bool error = false;

daabb EdgeDab(double3 ea0, double3 ea1, double3 da0, double3 da1, double padding){


    double3 sa0 = ea0;
    sa0.x += da0.x;
    sa0.y += da0.y;
    sa0.z += da0.z;

    double3 sa1 = ea1;
    sa1.x += da1.x;
    sa1.y += da1.y;
    sa1.z += da1.z;

    double3 minPos;
    minPos.x = std::min(std::min(ea0.x, sa0.x), std::min(ea1.x, sa1.x));
    minPos.y = std::min(std::min(ea0.y, sa0.y), std::min(ea1.y, sa1.y));
    minPos.z = std::min(std::min(ea0.z, sa0.z), std::min(ea1.z, sa1.z));

    double3 maxPos;
    maxPos.x = std::max(std::max(ea0.x, sa0.x), std::max(ea1.x, sa1.x));
    maxPos.y = std::max(std::max(ea0.y, sa0.y), std::max(ea1.y, sa1.y));
    maxPos.z = std::max(std::max(ea0.z, sa0.z), std::max(ea1.z, sa1.z));

    minPos.x -= padding;
    minPos.y -= padding;
    minPos.z -= padding;

    maxPos.x += padding;
    maxPos.y += padding;
    maxPos.z += padding;

    daabb bb;
    bb.min = minPos;
    bb.max = maxPos;
    return bb;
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

bool isLeaf(treenode node){
    return node.left < 0 && node.right < 0;
}


#include <unordered_set>
#include <algorithm>

bool checkPairResults(int numEdges, int maxPairs, const std::vector<int>& cpuPairs, const std::vector<int>& gpuPairs){
    for(int edgeIndex = 0; edgeIndex < numEdges; edgeIndex++){
        int base = edgeIndex * maxPairs;

        std::unordered_set<int> cpuSet;
        std::unordered_set<int> gpuSet;

        // Build CPU set
        for(int j = 0; j < maxPairs; j++){
            int other = cpuPairs[base + j];

            // Your CPU buffer is initialized to 0, so only treat entries
            // that were actually written as valid pairs.
            //
            // Better: replace this with a separate pair count if edge 0
            // can legitimately appear.
            if(other >= 0 && other < numEdges){
                cpuSet.insert(other);
            }
        }

        // Build GPU set
        for(int j = 0; j < maxPairs; j++){
            int other = gpuPairs[base + j];

            if(other >= 0 && other < numEdges){
                gpuSet.insert(other);
            }
        }

        // Check for duplicate CPU entries
        if(cpuSet.size() != std::count_if(
            cpuPairs.begin() + base,
            cpuPairs.begin() + base + maxPairs,
            [numEdges](int x){ return x >= 0 && x < numEdges; }))
        {
            std::cout << "CPU duplicate pair for edge "
                    << edgeIndex << std::endl;
            return false;
        }

        // Check for duplicate GPU entries
        if(gpuSet.size() != std::count_if(
            gpuPairs.begin() + base,
            gpuPairs.begin() + base + maxPairs,
            [numEdges](int x){ return x >= 0 && x < numEdges; }))
        {
            std::cout << "GPU duplicate pair for edge "
                    << edgeIndex << std::endl;
            return false;
        }

        // CPU -> GPU: make sure every CPU pair was found by GPU
        for(int other : cpuSet){
            if(gpuSet.find(other) == gpuSet.end()){
                std::cout << "GPU MISSING pair: "
                        << edgeIndex << " -> " << other << std::endl;
                return false;
            }
        }

        // GPU -> CPU: make sure GPU didn't produce an extra pair
        for(int other : gpuSet){
            if(cpuSet.find(other) == cpuSet.end()){
                std::cout << "GPU EXTRA pair: "
                        << edgeIndex << " -> " << other << std::endl;
                return false;
            }
        }
    }

    return true;
}


void BvhBuilder::TestEdgeBvh(
    ComputeDispatcher* dispatcher,
    int numEdges,
    const std::string& EDGE_TREE_NODES,
    const std::string& EDGE_TREE_DABS,
    const std::string& EDGE_AABB,
    const std::string& EDGES,
    const std::string& POSITIONS,
    double dabPadding,
    BvhBuilder* bvhBuilder
){
    const int totalNodes = numEdges * 2 - 1;
    const int leafStart = numEdges - 1;
    const int numLeafs = numEdges; // [n-1, ..., 2n-1] are leaf nodes
    const int numInternals = numEdges - 1; // [0 .. n - 2] inernal nodes 

    bool error = false;

    

    std::vector<edge> edges;
    dispatcher->GetBufferManager()->getData(EDGES, edges);

    std::vector<double3> positions;
    dispatcher->GetBufferManager()->getData(POSITIONS, positions);


    if(edges.size() != numEdges){
        std::cerr << "num edges dont match" << std::endl;
        std::cerr << "numEdges=" << numEdges << " edges.size()=" << edges.size() << std::endl;
        error = true;
    }

    

    int maxPairs = 512;

    const std::string PAIR_BUFFER = "pairBuffer";
    ComputeUtilities::ensureBuffer<int>(PAIR_BUFFER, numEdges * maxPairs, dispatcher->GetBufferManager());

    std::vector<double3> displacements;
    for(int i = 0; i < dispatcher->GetBufferManager()->NumElements(POSITIONS); i++){
        displacements.push_back(double3(0.1,0.0,1.1));
    }

    std::string tmpDisplacements = "tmpDisplacmentsBuildBvh";
    ComputeUtilities::ensureBuffer<double3>(tmpDisplacements, positions.size(), dispatcher->GetBufferManager());
    dispatcher->GetBufferManager()->setData(tmpDisplacements, displacements);


    bvhBuilder->UpdateEnlargeEdge(
        POSITIONS, 
        tmpDisplacements, 
        EDGES,
        dabPadding
    );

    std::vector<treenode> treeNodes;
    dispatcher->GetBufferManager()->getData(EDGE_TREE_NODES, treeNodes);

    std::vector<daabb> treeDabs;
    dispatcher->GetBufferManager()->getData(EDGE_TREE_DABS, treeDabs);

    std::vector<daabb> edgeDabs;
    dispatcher->GetBufferManager()->getData(EDGE_AABB, edgeDabs);
    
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

    DispatchConfig eeBroadphase(numEdges);
    eeBroadphase.Buffer(POSITIONS);
    eeBroadphase.Buffer(EDGES);
    eeBroadphase.Buffer(EDGE_TREE_NODES);
    eeBroadphase.Buffer(EDGE_TREE_DABS);
    std::string tmpPairs = "eeTestpairs";
    ComputeUtilities::ensureBuffer<int>(tmpPairs, numEdges * maxPairs, dispatcher->GetBufferManager());
    eeBroadphase.Buffer(tmpPairs);
    eeBroadphase.Buffer(tmpDisplacements);
    eeBroadphase.Uniform("numEdges", (unsigned int)numEdges);
    eeBroadphase.Uniform("dabPadding", (double)dabPadding);
    eeBroadphase.Uniform("maxPairs", (unsigned int)maxPairs);
    dispatcher->Dispatch("test_ee_broadphase.comp", eeBroadphase);

    std::vector<int> gpuPairs;
    dispatcher->GetBufferManager()->getData(tmpPairs, gpuPairs);
    

    // print helper contents
    std::vector<int> cpuPairs1(numEdges * maxPairs, -1);

    for(int edgeIndex = 0; edgeIndex < numEdges; edgeIndex++){
        edge e = edges[edgeIndex];
        double3 ea0 = positions[e.a];
        double3 ea1 = positions[e.b];

        if(e.a >= displacements.size() || e.a < 0 || e.b >= displacements.size() || e.b < 0){
            std::cerr << "Displacements size=" << displacements.size() << std::endl;
            std::cerr << "problematic edge ab=" << e.a << " " << e.b << std::endl;
            error = true;
            continue;
        }

        double3 da0 = displacements[e.a];
        double3 da1 = displacements[e.b];

        daabb queryDab = EdgeDab(ea0, ea1, da0, da1, dabPadding);
        int pairCount = 0;
        int pairBase = maxPairs * edgeIndex;

        for(int otherEdgeIndex = 0; otherEdgeIndex < numEdges; otherEdgeIndex++){
            edge oe = edges[otherEdgeIndex];
            double3 eb0 = positions[oe.a];
            double3 eb1 = positions[oe.b];

            if(oe.a >= displacements.size() || oe.a < 0 || oe.b >= displacements.size() || oe.b < 0){
                std::cerr << "Displacements size=" << displacements.size() << std::endl;
                std::cerr << "problematic edge ab=" << oe.a << " " << oe.b << std::endl;
                error = true;
                continue;
            }

            double3 db0 = displacements[oe.a];
            double3 db1 = displacements[oe.b];
            daabb otherDab = EdgeDab(eb0, eb1, db0, db1, dabPadding);
            
            if(otherEdgeIndex == edgeIndex){
                continue;
            }

            if(
                e.a == oe.a ||
                e.a == oe.b ||
                e.b == oe.a ||
                e.b == oe.b
            ){
                continue;
            }

            /*if(otherEdgeIndex < edgeIndex){
                continue;
            }*/

            if(dabIntersects(queryDab, otherDab)){
                cpuPairs1[pairBase + pairCount] = otherEdgeIndex;
                pairCount++;
            }
        }

    }

    {
        bool checkPassed = checkPairResults(
            numEdges,
            maxPairs, 
            cpuPairs1,
            gpuPairs
        );

        if(!checkPassed){
            error = true;
            std::cerr << "cpu-gpu naiive traversal had ERROR\n";
        }else{
            std::cerr << "cpu-gpu naiive traversal MATCHES\n";
        }
    }

    std::vector<int> cpuPairs2(numEdges * maxPairs, -1);


    // check traversal too
    for(int edgeIndex = 0; edgeIndex < numEdges; edgeIndex++){
        edge tedge = edges[edgeIndex];

        int stack[64];
        int stacksize = 0;
        stack[stacksize++] = 0;

        double3 ea0 = positions[tedge.a];
        double3 ea1 = positions[tedge.b];
        double3 da0 = displacements[tedge.a];
        double3 da1 = displacements[tedge.b];

        daabb queryDab = EdgeDab(ea0, ea1, da0, da1, dabPadding);

        unsigned int pairCount = 0;
        unsigned int pairBase = edgeIndex * maxPairs;
    

        while(stacksize > 0){
            int nodeIdx = stack[--stacksize];

            treenode tn = treeNodes[nodeIdx];

            if(!dabIntersects(queryDab, treeDabs[nodeIdx])){
                continue;
            }

            if(isLeaf(tn)){
                uint otherEdgeIndex = uint(tn.objectIndex);
                
                if(otherEdgeIndex == edgeIndex){
                    continue;
                }

                

                edge oedge = edges[otherEdgeIndex];

                if(
                    tedge.a == oedge.a ||
                    tedge.a == oedge.b ||
                    tedge.b == oedge.a ||
                    tedge.b == oedge.b
                ){
                    continue;
                }

                /*if(otherEdgeIndex < edgeIndex){
                    continue;
                }*/


                double3 eb0 = positions[oedge.a];
                double3 eb1 = positions[oedge.b];
                double3 db0 = displacements[oedge.a];
                double3 db1 = displacements[oedge.b];

                daabb otherEdgeDab = EdgeDab(eb0, eb1, db0, db1, dabPadding);

                if(dabIntersects(queryDab, otherEdgeDab)){

                    cpuPairs2[pairBase + pairCount] = int(otherEdgeIndex);
                    pairCount++;
                }
            }else{
                // Internal node
                if (tn.left >= 0)
                {
                    stack[stacksize++] = tn.left;
                }

                if (tn.right >= 0)
                {
                    stack[stacksize++] = tn.right;
                }
            }

        }
    }

    {
        bool checkPassed1 = checkPairResults(
            numEdges,
            maxPairs, 
            cpuPairs1,
            cpuPairs2
        );
        if(!checkPassed1){
            std::cerr << "cpu-cpu traversal had ERROR\n";
            error = true;
        }else{
            std::cerr << "cpu-cpu traversal MATCHES\n";

        }

        bool checkPassed2 = checkPairResults(
            numEdges,
            maxPairs, 
            cpuPairs1,
            gpuPairs
        );

        if(!checkPassed1){
            std::cerr << "cpu-gpu BVH traversal had ERROR\n";
            error = true;
        }else{
            std::cerr << "cpu-gpu BVH traversal MATCHES\n";

        }
        
    }


    if(error){
        std::cout << "----------------BVHRESULTS: FAIL" << std::endl; 
    }else{
        std::cout << "----------------BVHRESULTS: PASS" << std::endl; 

    }

}