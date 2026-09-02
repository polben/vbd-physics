#include "toi_calculator.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include <vector>

ToiCalculator::ToiCalculator(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder){
    this->dispatcher = dispatcher;
    this->bvhBuilder = bvhBuilder;
}



double ToiCalculator::MinEdgeTOI(const std::string& positions, const std::string& dispalcements, const std::string& edges, double dabPadding){
    int numEdges = dispatcher->GetBufferManager()->NumElements(edges);

    ComputeUtilities::ensureBuffer<double>(EDGE_TOI, numEdges, dispatcher->GetBufferManager());
    
    const std::string MinDistances = "minEdgeDistances";
    ComputeUtilities::ensureBuffer<double>(MinDistances, numEdges, dispatcher->GetBufferManager());

    DispatchConfig edgeTOIConfig(numEdges);
    edgeTOIConfig.Buffer(positions);
    edgeTOIConfig.Buffer(dispalcements);
    edgeTOIConfig.Buffer(edges);
    edgeTOIConfig.Buffer(EDGE_TOI);
    edgeTOIConfig.Buffer(MinDistances);

    edgeTOIConfig.Uniform("numEdges", (unsigned int)numEdges);
    edgeTOIConfig.Uniform("accdContactThrehold", (double)minDistanceTarget);
    edgeTOIConfig.Uniform("maxAccdIterations", (unsigned int)maxAccdIterations);
    //edgeTOIConfig.Uniform("accdConservativeRescaling", (double)0.9);

    
    dispatcher->Dispatch("toi_edge_edge.comp", edgeTOIConfig);
    
    std::vector<double> minDistances;
    dispatcher->GetBufferManager()->getData(MinDistances, minDistances);
    double minDist = 1.0;
    for(int i = 0; i < numEdges; i++){
        if(minDistances[i] < minDist){
            minDist = minDistances[i];
        }
    }

    //std::cout << "ACCD result min distance: " << minDist << std::endl;


    std::vector<double> edgeTois;
    dispatcher->GetBufferManager()->getData(EDGE_TOI, edgeTois);


    double minEdgeToi = 1.0;
    for(int i = 0; i < edgeTois.size(); i++){
        if(edgeTois[i] < minEdgeToi){
            minEdgeToi = edgeTois[i];
        }
    }

    if(minEdgeToi < 0){
        std::cerr << "accd ran out of iterations for edge-edge toi" << std::endl;
        //return 0.0;
    }

    // std::cout << minEdgeToi << std::endl;

    return minEdgeToi;
}

double ToiCalculator::MinBoundaryTOI(const std::string& positions, const std::string& dispalcements, const daabb& boundary){
    int numVertices = dispatcher->GetBufferManager()->NumElements(positions);

    ComputeUtilities::ensureBuffer<double>(VERTEX_TOI, numVertices, dispatcher->GetBufferManager());

    std::string MinDistances = "minDistancesWallPoint";

    ComputeUtilities::ensureBuffer<double>(MinDistances, numVertices, dispatcher->GetBufferManager());

    DispatchConfig vertexBoundaryTOIConfig(numVertices);
    vertexBoundaryTOIConfig.Buffer(positions);
    vertexBoundaryTOIConfig.Buffer(dispalcements);
    vertexBoundaryTOIConfig.Buffer(VERTEX_TOI);
    vertexBoundaryTOIConfig.Buffer(MinDistances);

    vertexBoundaryTOIConfig.Uniform("numVertices", (unsigned int)numVertices);
    vertexBoundaryTOIConfig.Uniform("minDistanceTarget", (double)minDistanceTarget);
    //vertexBoundaryTOIConfig.Uniform("maxAccdIterations", (unsigned int)maxAccdIterations);
    vertexBoundaryTOIConfig.Uniform("minBounds", boundary.min);
    vertexBoundaryTOIConfig.Uniform("maxBounds", boundary.max);

    
    dispatcher->Dispatch("toi_boundary.comp", vertexBoundaryTOIConfig);
    
    

    std::vector<double> vertexTOIs;
    dispatcher->GetBufferManager()->getData(VERTEX_TOI, vertexTOIs);

    bool iterationCapReached = false;
    double minVertexTOI = 1.0;
    for(int i = 0; i < vertexTOIs.size(); i++){
        double toi = vertexTOIs[i];
        if(toi < 0){
            iterationCapReached = true;
        }

        if(std::abs(toi) < minVertexTOI){
            minVertexTOI = std::abs(toi);
        }
    }

    std::vector<double> minDistances;
    dispatcher->GetBufferManager()->getData(MinDistances, minDistances);
    double minDist = 9999.0;
    for(int i = 0; i < minDistances.size(); i++) {
        if(minDistances[i] < minDist){
            minDist = minDistances[i];
        }
    }

    //std::cout << "min_distance=" << minDist << std::endl;
    //std::cout << "toi_for_this_step=" << minVertexTOI << std::endl;

    if(iterationCapReached){
        std::cerr << "accd ran out of iterations for vertex-boundary toi" << std::endl;
        minVertexTOI = 0.0;
    }

    //std::cout << minVertexTOI << std::endl;
    return minVertexTOI;
}
