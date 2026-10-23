#include "gradient_descent_minimizer.h"

#include "base_algorithm.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "dispatch_config.h"

GradientDescentMinimizer::GradientDescentMinimizer(IpcSolver* solver) : BaseAlgorithm(solver){

}

void GradientDescentMinimizer::Minimize(const std::string& X, const std::string& G, int solverIteration){

    startComputeDuration();

    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numGradients = bm->NumElements(G);
    int numNodes = bm->NumElements(X);

    if(numGradients != numNodes){
        std::cerr << "BarzilaiBorweinMinimizer::Minimize: invalid parameters";
        return;
    }

    ComputeUtilities::ensureBuffer<dvec3>(DX, numNodes, bm);
    

    DispatchConfig gradientDescentConfig(numGradients);
    gradientDescentConfig.Buffer(G);
    gradientDescentConfig.Buffer(DX);
    gradientDescentConfig.Uniform("numElements", (unsigned int)numGradients);
    gradientDescentConfig.Uniform("stepsize", (double)0.1);
    Dispatcher()->Dispatch("gradient_descent_step.comp", gradientDescentConfig);
   
    endComputeDuration();
}
