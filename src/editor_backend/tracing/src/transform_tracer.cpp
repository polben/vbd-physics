#include "transform_tracer.h"

#include "base_widget.h"
#include "color_utils.h"
#include "graphics_data.h"
#include "ray_utils.h"
#include "scalars_math.h"
#include "selection.h"
#include "transform.h"
#include "user_input.h"
#include <memory>
#include <vector>

TransformTracer::TransformTracer(){
}

Transform* TransformTracer::Select(std::vector<std::unique_ptr<Transform>>& transforms, UserInput* userInput, 
    std::unique_ptr<Selection>& selectionLogic,  GraphicsData* debugData){
        
    SelectionData selectionData = IntersectTransforms(transforms, userInput, debugData);
    
    Transform* selectedTransform = selectionLogic->Select(selectionData, userInput);

    if(debugData && selectedTransform){
        debugData->Add(Graphics::Box(selectedTransform->BoundingAABB()));
    }

    return selectedTransform;
}

SelectionData TransformTracer::IntersectTransforms(std::vector<std::unique_ptr<Transform>>& transforms, UserInput* userInput, GraphicsData* debugData){

    std::vector<float3> intersectionPoints;
    std::vector<float3> intersectionNormals;
    std::vector<float> intersectionDistances;
    std::vector<Transform*> intersectedTransforms;


    for(std::unique_ptr<Transform>& transform : transforms){

        float3 intersectionPoint;
        float3 intersectionNormal;
        float intersectionDistance;
        aabb testedBound;

        if(RayUtils::IntersectsTransform(userInput->mouseRay, transform.get(),
            &intersectionPoint,
            &intersectionDistance,
            &intersectionNormal,
            &testedBound)
        ){
            intersectionPoints.push_back(intersectionPoint);
            intersectionDistances.push_back(float3::distance(intersectionPoint, userInput->mouseRay.origin));
            intersectedTransforms.push_back(transform.get());
            intersectionNormals.push_back(intersectionNormal);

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
    result.intersectedTransforms = intersectedTransforms;
    result.intersectionDistances = intersectionDistances;
    result.intersectionNormals = intersectionNormals;
    result.intersectionPoints = intersectionPoints;

    return result;
}
