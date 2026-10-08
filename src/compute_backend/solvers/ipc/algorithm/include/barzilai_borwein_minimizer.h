#pragma once


#include "base_algorithm.h"
#include "compute_dispatcher.h"

class BarzilaiBorweinMinimizer : public BaseAlgorithm{
public:
    BarzilaiBorweinMinimizer(ComputeDispatcher* dispatcher);

    void Minimize(const std::string& X, const std::string& G, int solverIteration);

    const std::string& GetDX(){ return DX; }
private:

    std::string X_PREV = "bbPrevNodalPositions";
    std::string G_PREV = "bbPrevGradients";
    std::string DX_BB = "bbPositionDifference";
    std::string DG_BB = "bbGradientDifference";

    std::string DX = "barzilaiBorweinMinimizerSolutionMinimizer";

};