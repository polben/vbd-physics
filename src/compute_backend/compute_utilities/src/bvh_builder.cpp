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
    
        // ============================================================
    // CPU validation of generated BVH AABBs
    // ============================================================

    std::vector<daabb> gpuTreeDabs;
    std::vector<daabb> edgeDabs;
    std::vector<treenode> treeStructure;

    // Query the GPU-generated buffers back to CPU.
    bufferManager->getData(EDGE_TREE_DABS, gpuTreeDabs);
    bufferManager->getData(EDGE_AABB, edgeDabs);
    bufferManager->getData(EDGE_TREE_NODES, treeStructure);

    if(static_cast<int>(gpuTreeDabs.size()) != totalNodes)
    {
        std::cerr
            << "BVH validation failed: expected "
            << totalNodes
            << " tree AABBs, got "
            << gpuTreeDabs.size()
            << std::endl;

        return false;
    }

    if(static_cast<int>(edgeDabs.size()) != numEdges)
    {
        std::cerr
            << "BVH validation failed: expected "
            << numEdges
            << " edge AABBs, got "
            << edgeDabs.size()
            << std::endl;

        return false;
    }

    if(static_cast<int>(treeStructure.size()) != totalNodes)
    {
        std::cerr
            << "BVH validation failed: expected "
            << totalNodes
            << " tree nodes, got "
            << treeStructure.size()
            << std::endl;

        return false;
    }


    // ------------------------------------------------------------
    // DAABB union
    // ------------------------------------------------------------

    auto unionDAABB = [](const daabb& a, const daabb& b)
    {
        daabb result;

        result.min.x = std::min(a.min.x, b.min.x);
        result.min.y = std::min(a.min.y, b.min.y);
        result.min.z = std::min(a.min.z, b.min.z);

        result.max.x = std::max(a.max.x, b.max.x);
        result.max.y = std::max(a.max.y, b.max.y);
        result.max.z = std::max(a.max.z, b.max.z);

        return result;
    };


    // ------------------------------------------------------------
    // Floating-point comparison
    // ------------------------------------------------------------

    auto nearlyEqual = [](double a, double b)
    {
        constexpr double absEpsilon = 1e-9;
        constexpr double relEpsilon = 1e-9;

        const double diff = std::abs(a - b);

        if(diff <= absEpsilon)
            return true;

        const double scale =
            std::max(std::abs(a), std::abs(b));

        return diff <= scale * relEpsilon;
    };


    auto equalDAABB = [&](const daabb& a, const daabb& b)
    {
        return
            nearlyEqual(a.min.x, b.min.x) &&
            nearlyEqual(a.min.y, b.min.y) &&
            nearlyEqual(a.min.z, b.min.z) &&
            nearlyEqual(a.max.x, b.max.x) &&
            nearlyEqual(a.max.y, b.max.y) &&
            nearlyEqual(a.max.z, b.max.z);
    };


    // ------------------------------------------------------------
    // Build CPU ground-truth tree bounds.
    //
    // Leaves use the exact EDGE_AABB buffer generated by the GPU.
    // Internal nodes are calculated from the CPU-side tree topology.
    // ------------------------------------------------------------

    std::vector<daabb> cpuTreeDabs(totalNodes);
    std::vector<bool> computed(totalNodes, false);


    // Copy edge AABBs into their corresponding leaf nodes.
    for(int i = 0; i < numEdges; ++i)
    {
        const int leafNode = leafStart + i;

        cpuTreeDabs[leafNode] = edgeDabs[i];
        computed[leafNode] = true;
    }


    // Resolve internal nodes bottom-up.
    //
    // We intentionally use the left/right topology instead of
    // relying on node indices being in a particular evaluation order.
    bool progress = true;

    while(progress)
    {
        progress = false;

        for(int node = 0; node < numInternals; ++node)
        {
            if(computed[node])
                continue;

            const treenode& n = treeStructure[node];

            if(n.left < 0 || n.right < 0)
                continue;

            if(n.left >= totalNodes || n.right >= totalNodes)
            {
                std::cerr
                    << "BVH validation failed: invalid child index at node "
                    << node
                    << " (left=" << n.left
                    << ", right=" << n.right
                    << ")"
                    << std::endl;

                return false;
            }

            if(!computed[n.left] || !computed[n.right])
                continue;

            cpuTreeDabs[node] =
                unionDAABB(
                    cpuTreeDabs[n.left],
                    cpuTreeDabs[n.right]
                );

            computed[node] = true;
            progress = true;
        }
    }


    // Make sure the CPU reduction actually resolved the complete tree.
    for(int node = 0; node < totalNodes; ++node)
    {
        if(!computed[node])
        {
            const treenode& n = treeStructure[node];

            std::cerr
                << "BVH validation failed: could not resolve node "
                << node
                << " (parent=" << n.parent
                << ", left=" << n.left
                << ", right=" << n.right
                << ", objectIndex=" << n.objectIndex
                << ")"
                << std::endl;

            return false;
        }
    }


    // ------------------------------------------------------------
    // 1. Validate GPU leaf AABBs against EDGE_AABB.
    // ------------------------------------------------------------

    bool leafValidationPassed = true;

    for(int i = 0; i < numEdges; ++i)
    {
        const int node = leafStart + i;

        if(!equalDAABB(gpuTreeDabs[node], edgeDabs[i]))
        {
            leafValidationPassed = false;

            std::cerr
                << "BVH leaf mismatch at node "
                << node
                << " (edge " << i << ")"
                << std::endl;
        }
    }


    // ------------------------------------------------------------
    // 2. Validate every GPU internal node locally.
    //
    // This checks:
    //
    //     GPU parent AABB ==
    //     union(GPU left AABB, GPU right AABB)
    //
    // This is useful for detecting errors specifically in
    // grow_tree_nodes.comp.
    // ------------------------------------------------------------

    bool hierarchyValidationPassed = true;

    for(int node = 0; node < numInternals; ++node)
    {
        const treenode& n = treeStructure[node];

        if(n.left < 0 ||
           n.right < 0 ||
           n.left >= totalNodes ||
           n.right >= totalNodes)
        {
            hierarchyValidationPassed = false;

            std::cerr
                << "Invalid hierarchy at node "
                << node
                << " (left=" << n.left
                << ", right=" << n.right
                << ")"
                << std::endl;

            continue;
        }

        const daabb expected =
            unionDAABB(
                gpuTreeDabs[n.left],
                gpuTreeDabs[n.right]
            );

        if(!equalDAABB(expected, gpuTreeDabs[node]))
        {
            hierarchyValidationPassed = false;

            std::cerr
                << "GPU hierarchy AABB mismatch at node "
                << node
                << " (left=" << n.left
                << ", right=" << n.right
                << ")"
                << std::endl;

            std::cerr
                << "  expected min: "
                << expected.min.x << ", "
                << expected.min.y << ", "
                << expected.min.z
                << std::endl;

            std::cerr
                << "  actual min:   "
                << gpuTreeDabs[node].min.x << ", "
                << gpuTreeDabs[node].min.y << ", "
                << gpuTreeDabs[node].min.z
                << std::endl;

            std::cerr
                << "  expected max: "
                << expected.max.x << ", "
                << expected.max.y << ", "
                << expected.max.z
                << std::endl;

            std::cerr
                << "  actual max:   "
                << gpuTreeDabs[node].max.x << ", "
                << gpuTreeDabs[node].max.y << ", "
                << gpuTreeDabs[node].max.z
                << std::endl;
        }
    }


    // ------------------------------------------------------------
    // 3. Compare the complete GPU tree against the CPU ground truth.
    // ------------------------------------------------------------

    bool groundTruthPassed = true;

    for(int node = 0; node < totalNodes; ++node)
    {
        if(!equalDAABB(
                cpuTreeDabs[node],
                gpuTreeDabs[node]))
        {
            groundTruthPassed = false;

            const treenode& n = treeStructure[node];

            std::cerr
                << "BVH ground-truth mismatch at node "
                << node
                << std::endl;

            std::cerr
                << "  parent: "
                << n.parent
                << std::endl;

            std::cerr
                << "  left:   "
                << n.left
                << std::endl;

            std::cerr
                << "  right:  "
                << n.right
                << std::endl;

            std::cerr
                << "  object: "
                << n.objectIndex
                << std::endl;

            std::cerr
                << "  CPU min: "
                << cpuTreeDabs[node].min.x << ", "
                << cpuTreeDabs[node].min.y << ", "
                << cpuTreeDabs[node].min.z
                << std::endl;

            std::cerr
                << "  GPU min: "
                << gpuTreeDabs[node].min.x << ", "
                << gpuTreeDabs[node].min.y << ", "
                << gpuTreeDabs[node].min.z
                << std::endl;

            std::cerr
                << "  CPU max: "
                << cpuTreeDabs[node].max.x << ", "
                << cpuTreeDabs[node].max.y << ", "
                << cpuTreeDabs[node].max.z
                << std::endl;

            std::cerr
                << "  GPU max: "
                << gpuTreeDabs[node].max.x << ", "
                << gpuTreeDabs[node].max.y << ", "
                << gpuTreeDabs[node].max.z
                << std::endl;
        }
    }


    // ------------------------------------------------------------
    // Final validation result
    // ------------------------------------------------------------

    const bool validationPassed =
        leafValidationPassed &&
        hierarchyValidationPassed &&
        groundTruthPassed;

    if(validationPassed)
    {
        std::cout
            << "BVH validation PASSED: "
            << totalNodes
            << " nodes match CPU ground truth."
            << std::endl;
    }
    else
    {
        std::cerr
            << "BVH validation FAILED."
            << std::endl;

        std::cerr
            << "  Leaf validation:      "
            << (leafValidationPassed ? "PASS" : "FAIL")
            << std::endl;

        std::cerr
            << "  GPU hierarchy:        "
            << (hierarchyValidationPassed ? "PASS" : "FAIL")
            << std::endl;

        std::cerr
            << "  CPU ground truth:     "
            << (groundTruthPassed ? "PASS" : "FAIL")
            << std::endl;
    }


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