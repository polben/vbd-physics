#include "contact_utilities.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"


ContactUtility::ContactUtility(ComputeDispatcher* dispatcher, double barrierEpsilon){
    this->dispatcher = dispatcher;
    this->barrierEpsilon = barrierEpsilon;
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
