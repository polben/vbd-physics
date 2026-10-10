#pragma once


#include "base_algorithm.h"
#include "compute_dispatcher.h"

class GradientDescentMinimizer : public BaseAlgorithm{
public:
    GradientDescentMinimizer(ComputeDispatcher* dispatcher);

    void Minimize(const std::string& X, const std::string& G, int solverIteration);

    const std::string& GetDX(){ return DX; }

private:

    std::string DX = "gradientDescentMinimizerSolutionMinimizer";

};