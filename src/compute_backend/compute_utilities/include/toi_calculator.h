#pragma once

#include "bvh_builder.h"
#include "compute_dispatcher.h"


class ToiCalculator{
public:
    ToiCalculator(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder);

    double MinEdgeTOI(const std::string& positions, const std::string& dispalcements, const std::string& edges, double dabPadding);
    double MinBoundaryTOI(const std::string& positions, const std::string& dispalcements, const double3& minBounds, const double3& maxBounds);

    unsigned int maxAccdIterations = 0;

private:

private:
    ComputeDispatcher* dispatcher;
    BvhBuilder* bvhBuilder;

    const std::string EDGE_TOI = "edgeToiBufferTC";
    const std::string VERTEX_TOI = "vertexToiBufferTC";
};