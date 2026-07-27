#include "tracable_tracer.h"

#include "color_utils.h"
#include "graphics_data.h"
#include "ray_utils.h"
#include "scalars_math.h"
#include "selection.h"
#include "tracable.h"
#include "user_input.h"
#include <memory>
#include <vector>
#include "transform.h"

TracableTracer::TracableTracer(){
}

Tracable* TracableTracer::Select(const std::vector<Tracable*>& tracables, UserInput* userInput, 
    std::unique_ptr<Selection>& selectionLogic,  GraphicsData* debugData){
        
    SelectionData selectionData = IntersectTracables(tracables, userInput, debugData);
    
    Tracable* selectedTracable = selectionLogic->Select(selectionData, userInput);

    if(debugData && selectedTracable){
        std::vector<obb> obs = selectedTracable->GetOBBs();
        for(obb& ob : obs){
            //debugData->Add(Graphics::Box(ob));
        }
    }

    return selectedTracable;
}


SelectionData TracableTracer::IntersectTracables(const std::vector<Tracable*>& tracables, UserInput* userInput, GraphicsData* debugData){

    std::vector<float3> intersectionPoints;
    std::vector<float3> intersectionNormals;
    std::vector<float3> intersectionLocalNormals;

    std::vector<float> intersectionDistances;
    
    std::vector<Tracable*> intersectedTracables;


    for(Tracable* tracable : tracables){

        float3 minTracableIntersection;
        float3 minTracableIntersectionNormal;
        float3 minTracableIntersectionLocalNormal;
        float minTracableIntersectionDistance;

        aabb testedBound;

        if(dynamic_cast<Transform*>(tracable) != nullptr){ // tracing for transforms, dont leave gaps
            if(RayUtils::IntersectsAABB(
                userInput->mouseRay,
                tracable->TotalAABB(),
                &minTracableIntersection,
                &minTracableIntersectionNormal
            ))
            {
                intersectionPoints.push_back(minTracableIntersection);
                intersectionDistances.push_back(float3::distance(minTracableIntersection, userInput->mouseRay.origin));
                intersectedTracables.push_back(tracable);
                intersectionNormals.push_back(minTracableIntersectionNormal);
                intersectionLocalNormals.push_back(minTracableIntersectionNormal);

            }
        }else{
            if(RayUtils::IntersectsOBBs(
                userInput->mouseRay,
                tracable->GetOBBs(),
                &minTracableIntersection,
                &minTracableIntersectionNormal,
                &minTracableIntersectionLocalNormal
            ))
            {
                intersectionPoints.push_back(minTracableIntersection);
                intersectionDistances.push_back(float3::distance(minTracableIntersection, userInput->mouseRay.origin));
                intersectedTracables.push_back(tracable);
                intersectionNormals.push_back(minTracableIntersectionNormal);
                intersectionLocalNormals.push_back(minTracableIntersectionLocalNormal);

            }
        }

        if(false && debugData){
            debugData->Add(
                Graphics::Box(
                    aabb(
                        (testedBound.min - testedBound.Center()) / 2 + testedBound.Center(), 
                        (testedBound.max - testedBound.Center()) / 2 + testedBound.Center()
                    ),
                    Colors::RGB
                )
            );
        }

    }

    SelectionData result;
    result.intersectedTracables = intersectedTracables;
    result.intersectionDistances = intersectionDistances;
    result.intersectionNormals = intersectionNormals;
    result.intersectionPoints = intersectionPoints;
    result.intersectionLocalNormals = intersectionLocalNormals;

    return result;
}
