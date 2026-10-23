#include "barzilai_borwein_minimizer.h"

#include "base_algorithm.h"
#include "compute_dispatcher.h"
#include "compute_utilities.h"
#include "ipc_solver.h"
#include <algorithm>

BarzilaiBorweinMinimizer::BarzilaiBorweinMinimizer(IpcSolver* solver) : BaseAlgorithm(solver){

}

void BarzilaiBorweinMinimizer::Minimize(const std::string& X, const std::string& G, int solverIteration){

    startComputeDuration();

    ComputeBufferManager* bm = Dispatcher()->GetBufferManager();

    int numGradients = bm->NumElements(G);
    int numNodes = bm->NumElements(X);

    if(numGradients != numNodes){
        std::cerr << "BarzilaiBorweinMinimizer::Minimize: invalid parameters";
        return;
    }

    ComputeUtilities::ensureBuffer<dvec3>(DX, numNodes, bm);
    ComputeUtilities::ensureBuffer<dvec3>(X_PREV, numNodes, bm);
    ComputeUtilities::ensureBuffer<dvec3>(G_PREV, numGradients, bm);
    ComputeUtilities::ensureBuffer<dvec3>(DG_BB, numGradients, bm);
    ComputeUtilities::ensureBuffer<dvec3>(DX_BB, numGradients, bm);
    

    if(solverIteration == 0){
        DispatchConfig initBBConfig(numNodes);
        initBBConfig.Buffer(X);
        initBBConfig.Buffer(G);
        initBBConfig.Buffer(DX);
        initBBConfig.Buffer(X_PREV);
        initBBConfig.Buffer(G_PREV);
        initBBConfig.Uniform("numElements", (unsigned int)numNodes);
        initBBConfig.Uniform("alpha", (double)0.01);
        Dispatcher()->Dispatch("bb_init.comp", initBBConfig);
    }else{
        DispatchConfig BBConfig(numNodes);
        BBConfig.Buffer(X);
        BBConfig.Buffer(G);
        BBConfig.Buffer(X_PREV);
        BBConfig.Buffer(G_PREV);
        BBConfig.Buffer(DX_BB);
        BBConfig.Buffer(DG_BB);
        BBConfig.Uniform("numElements", (unsigned int)numNodes);
        Dispatcher()->Dispatch("bb_difference.comp", BBConfig);

        double BBlong = 
            ComputeUtilities::DotDvec3(Dispatcher(), numGradients, 
                DX_BB, DX_BB) 
                /
            ComputeUtilities::DotDvec3(Dispatcher(), numGradients, 
                DX_BB , DG_BB);


        double BBshort = 
            ComputeUtilities::DotDvec3(Dispatcher(), numGradients, 
                DX_BB, DG_BB) 
                /
            ComputeUtilities::DotDvec3(Dispatcher(), numGradients, 
                DG_BB , DG_BB);


        // cap steps
        BBlong = std::clamp(BBlong, 1e-8, 1.0);
        BBshort = std::clamp(BBshort, 1e-8, 1.0);

        DispatchConfig finishBBConfig(numNodes);
        finishBBConfig.Buffer(X);
        finishBBConfig.Buffer(G);
        finishBBConfig.Buffer(X_PREV);
        finishBBConfig.Buffer(G_PREV);
        finishBBConfig.Buffer(DX);
        finishBBConfig.Uniform("numElements", (unsigned int)numNodes);
        finishBBConfig.Uniform("bbStepSize", (double)BBlong);
        Dispatcher()->Dispatch("bb_finish.comp", finishBBConfig);
        
    }


    endComputeDuration();
}
