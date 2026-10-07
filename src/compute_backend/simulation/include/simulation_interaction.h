#pragma once

#include "double_math.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "user_input.h"
#include <vector>
class SolverBase;


class GrabData{
public:
    std::vector<int> particleIndices;
    std::vector<dvec3> grabOffsets;
    dvec3 grabPlaneNormal;
    bool empty = true;
    dvec3 initIntersection;
    std::vector<particleinfo> oldInfos;

    void Clear(){
        particleIndices.clear();
        grabOffsets.clear();
        oldInfos.clear();

        empty = true;
    }    

    const std::vector<dvec3>& GetTransformedGrab(const dvec3& origin) {
        transformedGrab.resize(grabOffsets.size());


        for(int i = 0; i < grabOffsets.size(); i++){
            transformedGrab[i] = origin + grabOffsets[i];
        }

        return transformedGrab;
    }

private:
    std::vector<dvec3> transformedGrab;

};

class SimulationInteration{
public:
    SimulationInteration(SolverBase* solverBase);

    void Interact(const UserInput* uinput, GraphicsData* debugGraphics);
private:
    GrabData initGrabData(const dvec3& rayOrigin, const dvec3& rayDir, double proximity);

    bool rayPlaneIntersection(
        const dvec3& rayOrigin,
        const dvec3& rayDirection,
        const dvec3& planeOrigin,
        const dvec3& planeNormal,
        dvec3& intersection);

private:
    SolverBase* solverContext;
    std::vector<dvec3> currentPositions;
    std::vector<particleinfo> currentInfos;
    
    GrabData grabbedParticles;
};