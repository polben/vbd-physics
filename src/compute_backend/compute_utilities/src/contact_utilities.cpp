#include "contact_utilities.h"
#include "bvh_builder.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "graphics_data.h"
#include <vector>


ContactUtility::ContactUtility(ComputeDispatcher* dispatcher, BvhBuilder* bvhBuilder, double barrierEpsilon){
    this->dispatcher = dispatcher;
    this->barrierEpsilon = barrierEpsilon;
    this->bvhBuilder = bvhBuilder;
}

void ContactUtility::BoundaryGradient(const SimulationSettings& stepSettings, const std::string& X, const std::string& GRADIENT){
    int numVertices = dispatcher->GetBufferManager()->NumElements(X);
    
    DispatchConfig boundaryGradientConfig(numVertices);
    boundaryGradientConfig.Buffer(X);
    boundaryGradientConfig.Buffer(GRADIENT);

    boundaryGradientConfig.Uniform("numVertices", (unsigned int)numVertices);
    boundaryGradientConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);
    boundaryGradientConfig.Uniform("dt", (double)stepSettings.deltaTime);
    boundaryGradientConfig.Uniform("minBounds", (double3)stepSettings.bounds.min);
    boundaryGradientConfig.Uniform("maxBounds", (double3)stepSettings.bounds.max);
    boundaryGradientConfig.Uniform("barrierStiffness", (double)barrierStiffness);

    dispatcher->Dispatch("vertex_boundary_gradient.comp", boundaryGradientConfig);
}

void ContactUtility::BoundaryAP(const SimulationSettings& stepSettings, const std::string& X, const std::string& P, const std::string& AP){
    int numVertices = dispatcher->GetBufferManager()->NumElements(X);
    
    DispatchConfig barrierHessianConfig(numVertices);
    barrierHessianConfig.Buffer(X);
    barrierHessianConfig.Buffer(P);
    barrierHessianConfig.Buffer(AP);

    barrierHessianConfig.Uniform("numVertices", (unsigned int)numVertices);
    barrierHessianConfig.Uniform("barrierEpsilon", (double)barrierEpsilon);
    barrierHessianConfig.Uniform("dt", (double)stepSettings.deltaTime);
    barrierHessianConfig.Uniform("minBounds", (double3)stepSettings.bounds.min);
    barrierHessianConfig.Uniform("maxBounds", (double3)stepSettings.bounds.max);
    barrierHessianConfig.Uniform("barrierStiffness", (double)barrierStiffness);

    dispatcher->Dispatch("vertex_boundary_hessian.comp", barrierHessianConfig);
}




void ContactUtility::EdgeBarrierGradient(const SimulationSettings& stepSettings, const std::string& X, const std::string& EDGES, const std::string& GRADIENT, GraphicsData* debugData){
    int numEdges = dispatcher->GetBufferManager()->NumElements(EDGES);
    int numGradients = dispatcher->GetBufferManager()->NumElements(GRADIENT);

    ComputeUtilities::ensureBuffer<unsigned int>(LOCK_BUFFER, numGradients, dispatcher->GetBufferManager());
    
    DispatchConfig lockConfig(numGradients);
    lockConfig.Buffer(LOCK_BUFFER);
    lockConfig.Uniform("numElements", numGradients);
    dispatcher->Dispatch("lock_reset.comp", lockConfig);

    
    DispatchConfig edgeBarrierGradient(numEdges);
    edgeBarrierGradient.Buffer(X);
    edgeBarrierGradient.Buffer(EDGES);
    edgeBarrierGradient.Buffer(GRADIENT);
    edgeBarrierGradient.Buffer(LOCK_BUFFER);


    edgeBarrierGradient.Uniform("numEdges", (unsigned int)numEdges);
    edgeBarrierGradient.Uniform("barrierEpsilon", (double)barrierEpsilon);
    edgeBarrierGradient.Uniform("barrierStiffness", (double)barrierStiffness);
    edgeBarrierGradient.Uniform("deltatime", (double)stepSettings.deltaTime);

    dispatcher->Dispatch("edge_barrier_gradient.comp", edgeBarrierGradient);
    
}

void ContactUtility::EdgeBarrierAP(
    const SimulationSettings& stepSettings,
    const std::string& X, 
    const std::string& EDGES, 
    const std::string& P,
    const std::string& AP
){
    int numEdges = dispatcher->GetBufferManager()->NumElements(EDGES);
    int numAPs = dispatcher->GetBufferManager()->NumElements(AP);

    ComputeUtilities::ensureBuffer<unsigned int>(LOCK_BUFFER, numAPs, dispatcher->GetBufferManager());
    
    DispatchConfig lockConfig(numAPs);
    lockConfig.Buffer(LOCK_BUFFER);
    lockConfig.Uniform("numElements", numAPs);
    dispatcher->Dispatch("lock_reset.comp", lockConfig);


    DispatchConfig edgeBarrierHessian(numEdges);
    edgeBarrierHessian.Buffer(X);
    edgeBarrierHessian.Buffer(EDGES);
    edgeBarrierHessian.Buffer(P);
    edgeBarrierHessian.Buffer(AP);
    edgeBarrierHessian.Buffer(LOCK_BUFFER);
    //edgeBarrierHessian.Buffer(bvhBuilder->GetEdgeTreeNodes());
    //edgeBarrierHessian.Buffer(bvhBuilder->GetEdgeTreeDABs());

    edgeBarrierHessian.Uniform("numEdges", (unsigned int)numEdges);
    edgeBarrierHessian.Uniform("barrierEpsilon", (double)barrierEpsilon);
    edgeBarrierHessian.Uniform("barrierStiffness", (double)barrierStiffness);
    edgeBarrierHessian.Uniform("deltatime", (double)stepSettings.deltaTime);

    dispatcher->Dispatch("edge_barrier_hessian.comp", edgeBarrierHessian);
}