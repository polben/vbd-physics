#include "color_utils.h"
#include "compute_utilities.h"
#include "double_math.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "solver_base.h"
#include "simulation_interaction.h"
#include "user_input.h"
#include <vector>

SimulationInteration::SimulationInteration(SolverBase* solver){
    this->solverContext = solver;

    
}

void SimulationInteration::Interact(const UserInput* uinput, GraphicsData* debugGraphics){

    
    static double particleProximity = 0.3;

    

    dvec3 rayOrigin = dvec3(uinput->mouseRay.origin.x, uinput->mouseRay.origin.y, uinput->mouseRay.origin.z);
    dvec3 rayDir = dvec3(uinput->mouseRay.dir.x, uinput->mouseRay.dir.y, uinput->mouseRay.dir.z);


    if(uinput->isPressed("up")){
        particleProximity += 0.1;
    }

    if(uinput->isPressed("down")){
        particleProximity -= 0.1;
        if(particleProximity < 0.01){
            particleProximity = 0.01;
        }
    }

    if(uinput->leftMousePressed){
        grabbedParticles = initGrabData(rayOrigin, rayDir, particleProximity);

        if(!grabbedParticles.empty){
            std::vector<particleinfo> newInfos(grabbedParticles.oldInfos.size());
            for(int i = 0; i < newInfos.size(); i++){
                newInfos[i] = grabbedParticles.oldInfos[i];
                newInfos[i].SetDynamic(false);
            }

            ComputeUtilities::SetInfoIndexed(
                solverContext->Dispatcher(),
                solverContext->INFO,
                newInfos,
                grabbedParticles.particleIndices
            );
        }
    }

    if(uinput->leftMouseReleased){
        // reset sim state

        if(!grabbedParticles.empty){
            ComputeUtilities::SetInfoIndexed(
                solverContext->Dispatcher(),
                solverContext->INFO,
                grabbedParticles.oldInfos,
                grabbedParticles.particleIndices
            );
            
            if(!grabbedParticles.empty){
                grabbedParticles.Clear();
            }
        }
    }

    if(uinput->leftMouseDown){

        if(grabbedParticles.empty){
            return;
        }

        dvec3 currentIntersection;
        rayPlaneIntersection(rayOrigin, rayDir, grabbedParticles.initIntersection, 
            grabbedParticles.grabPlaneNormal, currentIntersection);


        const auto& grabbedPositions = grabbedParticles.GetTransformedGrab(currentIntersection);

        ComputeUtilities::SetDvec3Indexed(
            solverContext->Dispatcher(),
            solverContext->POSITION,
            grabbedPositions,
            grabbedParticles.particleIndices
        );

        for(const auto& pos : grabbedPositions){
            float3 tp = float3(pos.x, pos.y, pos.z);
            debugGraphics->addCircle(tp, 0.3f * particleProximity, Colors::Yellow);
        }

        debugGraphics->addCircle(
            float3(
                currentIntersection.x,
                currentIntersection.y,
                currentIntersection.z),
            particleProximity, Colors::Yellow);

    }

}

GrabData SimulationInteration::initGrabData(
    const dvec3& rayOrigin,
    const dvec3& rayDir,
    double proximity)
{
    GrabData result;

    solverContext->GetPositions(currentPositions);
    solverContext->GetInfos(currentInfos);

    
    if (currentPositions.empty()){
        return result;
    }

    double closestPontDistance = 9999999;
    int closestPoint = -1;

    for(int i = 0; i < currentPositions.size(); i++){
        const auto& pos = currentPositions[i];
        dvec3 eyeToPos = pos - rayOrigin;

        // Distance along the ray.
        double t = dvec3::dot(rayDir, eyeToPos);

        // Don't select particles behind the camera/ray origin.
        if (t < 0.0){
            continue;
        }

        dvec3 closestPointRay = rayOrigin + rayDir * t;

        double rayDistance = length(closestPointRay - pos);
        double apparentDistance = length(pos - rayOrigin);

        double distanceMeasure = rayDistance * 0.95  + apparentDistance * 0.05;

        if(distanceMeasure < closestPontDistance){
            closestPontDistance = distanceMeasure;
            closestPoint = i;
        }
    

    }
    
    if(closestPontDistance > 1.0){
        return result;
    }

    dvec3 closestPosition = currentPositions[closestPoint];

    
    
    // assign grab result
    result.grabPlaneNormal = rayDir;
    rayPlaneIntersection(rayOrigin, rayDir, closestPosition, 
        rayDir, result.initIntersection);


    // ------------------------------------------------------------
    // Find all particles around the anchor.
    // ------------------------------------------------------------

    for(int i = 0; i < currentPositions.size(); i++){
        const auto& pos = currentPositions[i];
        double distanceFromAnchor = length(pos - currentPositions[closestPoint]);

        if(distanceFromAnchor <= proximity){
            result.particleIndices.push_back(i);
            result.grabOffsets.push_back(pos - result.initIntersection);
            result.oldInfos.push_back(currentInfos[i]);
        }
        
    }
    
    

    if(result.particleIndices.size() > 0){
        result.empty = false;
    }else{
        result.empty = true;
    }

    return result;
}

bool SimulationInteration::rayPlaneIntersection(
    const dvec3& rayOrigin,
    const dvec3& rayDirection,
    const dvec3& planeOrigin,
    const dvec3& planeNormal,
    dvec3& intersection)
{
    double denominator = dvec3::dot(rayDirection, planeNormal);

    // Ray is parallel to the plane.
    if (std::abs(denominator) < 1e-8)
        return false;

    double t = dvec3::dot(
        planeOrigin - rayOrigin,
        planeNormal
    ) / denominator;

    // Optional: don't allow intersections behind the ray origin.
    if (t < 0.0)
        return false;

    intersection = rayOrigin + rayDirection * t;

    return true;
}

