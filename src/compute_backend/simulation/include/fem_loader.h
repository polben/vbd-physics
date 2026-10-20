#pragma once


#include "fem_data.h"
#include "poly_mesh.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include <vector>


class FemLoader{

public:
    FemLoader(SolverBase* solver);

    [[nodiscard]]
    bool TransferToSimulation(const FemData* femData, bodyid* outLoadedBody, const PolyMesh& polyMesh);


private:
    void GlobalizeEdgeIndices(std::vector<distanceconstraint>& constraints, int particleStart);
    void GlobalizeTriangleIndices(std::vector<triangle>& constraints, int particleStart);

private:
    SolverBase* solver;
    
    static std::vector<tetrahedron> ReconstructTetrahedrons(
        const std::vector<distanceconstraint>& distances,
        const std::vector<float3>& initialPositions,
        int particleStart
    );

};