#include "selection_click_trough.h"

#include "algorithm_utils.h"
#include "selection.h"
#include "transform.h"
#include "user_input.h"
#include <algorithm>
#include <vector>


Transform* SelectionClickThrough::Select(SelectionData& selectionData, UserInput* userInput) {


    if(userInput->leftMouseReleased){
        if(selectionData.intersectedTransforms.empty()){
            lastSelected = nullptr;
            return nullptr;
        }

        AlgorithmUtils::Sort(selectionData.intersectionDistances, 
            [&](int a, int b){
                if (selectionData.intersectionDistances[a] != selectionData.intersectionDistances[b]) {
                    return selectionData.intersectionDistances[a] < selectionData.intersectionDistances[b];
                }

                float3 intersectionA = selectionData.intersectionPoints[a];
                float3 intersectionB = selectionData.intersectionPoints[b];

                float distanceToTransformA = float3::distance(intersectionA, selectionData.intersectedTransforms[a]->getPosition());
                float distanceToTransformB = float3::distance(intersectionB, selectionData.intersectedTransforms[b]->getPosition());
                
                return distanceToTransformA < distanceToTransformB;
            },
            selectionData.intersectionNormals,
            selectionData.intersectionPoints,
            selectionData.intersectedTransforms
        );

        auto it = std::find(selectionData.intersectedTransforms.begin(), selectionData.intersectedTransforms.end(), lastSelected);

        if(it != selectionData.intersectedTransforms.end()){
            it++;
            if(it == selectionData.intersectedTransforms.end()){
                it = selectionData.intersectedTransforms.begin();
            }

            lastSelected = *it;
        }else{
            lastSelected = selectionData.intersectedTransforms.front();
        }
    }

    return lastSelected;
};