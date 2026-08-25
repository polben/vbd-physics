#pragma once

#include "bvh_builder.h"
#include "compute_dispatcher.h"


class ToiCalculator{
public:
    ToiCalculator(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder);

    double MinEdgeTOI(const std::string& positions, const std::string& dispalcements, const std::string& edges);


private:

private:
    ComputeDispatcher* dispatcher;
    BvhBuilder* bvhBuilder;

    const std::string EDGE_TOI = "edgeToiBufferTC";
};