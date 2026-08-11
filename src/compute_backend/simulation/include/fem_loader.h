#pragma once


#include "fem_data.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include <vector>


class FemLoader{

public:
    FemLoader(SolverBase* solver);

    [[nodiscard]]
    bool TransferToSimulation(const FemData* femData, bodyid* outLoadedBody);


private:
    void GlobalizeEdgeIndices(std::vector<distanceconstraint>& constraints, int particleStart);

private:
    SolverBase* solver;
    
};