#include "toi_calculator.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include <vector>

ToiCalculator::ToiCalculator(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder){
    this->dispatcher = dispatcher;
    this->bvhBuilder = bvhBuilder;
}



double ToiCalculator::MinEdgeTOI(const std::string& positions, const std::string& dispalcements, const std::string& edges){
    int numEdges = dispatcher->GetBufferManager()->NumElements(edges);

    ComputeUtilities::ensureBuffer<double>(EDGE_TOI, numEdges, dispatcher->GetBufferManager());

    DispatchConfig edgeTOIConfig(numEdges);
    edgeTOIConfig.Buffer(positions);
    edgeTOIConfig.Buffer(dispalcements);
    edgeTOIConfig.Buffer(edges);
    
    edgeTOIConfig.Buffer(bvhBuilder->GetEdgeTreeNodes());
    edgeTOIConfig.Buffer(bvhBuilder->GetEdgeTreeDABs());

    edgeTOIConfig.Buffer(EDGE_TOI);

    edgeTOIConfig.Uniform("numEdges", (unsigned int)numEdges);
    edgeTOIConfig.Uniform("dabPadding", (double)0.001);
    edgeTOIConfig.Uniform("accdContactThrehold", (double)0.0001);
    edgeTOIConfig.Uniform("maxAccdIterations", (unsigned int)100);

    
    dispatcher->Dispatch("toi_edge_edge.comp", edgeTOIConfig);
    

    std::vector<double> edgeTois;
    dispatcher->GetBufferManager()->getData(EDGE_TOI, edgeTois);


    double minEdgeToi = 1.0;
    for(int i = 0; i < edgeTois.size(); i++){
        if(edgeTois[i] < minEdgeToi){
            minEdgeToi = edgeTois[i];
        }
    }

    if(minEdgeToi < 0){
        std::cerr << "accd ran out of iterations" << std::endl;
    }

    // std::cout << minEdgeToi << std::endl;

    return minEdgeToi;
}
