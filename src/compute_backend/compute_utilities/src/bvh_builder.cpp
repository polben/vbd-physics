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

bool BvhBuilder::BuildEdgeBvh(const std::string& positions, const std::string& edges, GraphicsData* debugData){
    int numEdges = bufferManager->NumElements(edges);
    if(numEdges <= 0){
        std::cerr << "no edges provided" << std::endl;
        return false;
    }

    ComputeUtilities::ensureBuffer<unsigned int>(EDGE_INDEXES, numEdges, bufferManager);
    ComputeUtilities::ensureBuffer<unsigned int>(EDGE_MORTON_CODES, numEdges, bufferManager);
    ComputeUtilities::ensureBuffer<daabb>(EDGE_AABB, numEdges, bufferManager);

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

    

    return true;
}