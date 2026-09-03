#include "toi_calculator.h"
#include "compute_utilities.h"
#include "contact_utilities.h"
#include "dispatch_config.h"
#include <vector>

ToiCalculator::ToiCalculator(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder){
    this->dispatcher = dispatcher;
    this->bvhBuilder = bvhBuilder;
}



double ToiCalculator::MinEdgeTOI(const std::string& positions, const std::string& dispalcements, const std::string& edges, double dabPadding){
    int numEdges = dispatcher->GetBufferManager()->NumElements(edges);

    ComputeUtilities::ensureBuffer<double>(EDGE_TOI, numEdges, dispatcher->GetBufferManager());
    
    DispatchConfig edgeTOIConfig(numEdges);
    edgeTOIConfig.Buffer(positions);
    edgeTOIConfig.Buffer(dispalcements);
    edgeTOIConfig.Buffer(edges);
    edgeTOIConfig.Buffer(EDGE_TOI);

    edgeTOIConfig.Uniform("numEdges", (unsigned int)numEdges);

    
    dispatcher->Dispatch("toi_edge_edge.comp", edgeTOIConfig);
    
    

    std::vector<double> edgeTois;
    dispatcher->GetBufferManager()->getData(EDGE_TOI, edgeTois);


    double minEdgeToi = 1.0;
    for(int i = 0; i < edgeTois.size(); i++){
        if(edgeTois[i] < minEdgeToi){
            minEdgeToi = edgeTois[i];
        }
    }

    if(minEdgeToi == 0.0){
        std::cerr << "CLOSE EDGES STILL APPROACH" << std::endl;
        return 1.0;
    }

    if(minEdgeToi < 0.0){
        std::cerr << "ACCD OUT OF ITERATION, toi=" << minEdgeToi << std::endl;
        return 0.0;
    }

    return minEdgeToi;
}

double ToiCalculator::MinBoundaryTOI(const std::string& positions, const std::string& dispalcements, const daabb& boundary){
    
    
    
    int numVertices = dispatcher->GetBufferManager()->NumElements(positions);

    ComputeUtilities::ensureBuffer<double>(VERTEX_TOI, numVertices, dispatcher->GetBufferManager());


    DispatchConfig vertexBoundaryTOIConfig(numVertices);
    vertexBoundaryTOIConfig.Buffer(positions);
    vertexBoundaryTOIConfig.Buffer(dispalcements);
    vertexBoundaryTOIConfig.Buffer(VERTEX_TOI);

    vertexBoundaryTOIConfig.Uniform("numVertices", (unsigned int)numVertices);
    vertexBoundaryTOIConfig.Uniform("minBounds", boundary.min);
    vertexBoundaryTOIConfig.Uniform("maxBounds", boundary.max);

    
    dispatcher->Dispatch("toi_boundary.comp", vertexBoundaryTOIConfig);
    
    

    std::vector<double> tois;
    dispatcher->GetBufferManager()->getData(VERTEX_TOI, tois);


    double minToi = 1.0;
    for(int i = 0; i < tois.size(); i++){
        if(tois[i] < minToi){
            minToi = tois[i];
        }
    }

    if(minToi == 0.0){
        std::cerr << "CLOSE VERTICES STILL APPROACH" << std::endl;
        return 1.0;
    }

    if(minToi < 0.0){
        std::cerr << "WALL TOI NEATIVE, toi=" << minToi << std::endl;
        return 0.0;
    }


    return minToi;
}
