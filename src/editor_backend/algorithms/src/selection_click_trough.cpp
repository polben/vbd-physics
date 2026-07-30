#include "selection_click_trough.h"

#include "algorithm_utils.h"
#include "selection.h"
#include "tracable.h"
#include "user_input.h"
#include <algorithm>
#include <vector>


Tracable* SelectionClickThrough::Select(SelectionData& selectionData, UserInput* userInput) {


    if(userInput->leftMouseReleased && userInput->isDown("left_ctrl") || userInput->DoubleClicked){
        if(selectionData.intersectedTracables.empty()){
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

                aabb tracableBoundA = selectionData.intersectedTracables[a]->TotalAABB();
                aabb tracableBoundB = selectionData.intersectedTracables[b]->TotalAABB();

                float3 traceACenter = (tracableBoundA.min + tracableBoundA.max) / 2.0;
                float3 traceBCenter = (tracableBoundB.min + tracableBoundB.max) / 2.0;

                float distanceToTransformA = float3::distance(intersectionA, traceACenter);
                float distanceToTransformB = float3::distance(intersectionB, traceBCenter);
                
                return distanceToTransformA < distanceToTransformB;
            },
            selectionData.intersectionNormals,
            selectionData.intersectionPoints,
            selectionData.intersectedTracables
        );

        auto it = std::find(selectionData.intersectedTracables.begin(), selectionData.intersectedTracables.end(), lastSelected);

        if(it != selectionData.intersectedTracables.end()){
            it++;
            if(it == selectionData.intersectedTracables.end()){
                it = selectionData.intersectedTracables.begin();
            }

            lastSelected = *it;
        }else{
            lastSelected = selectionData.intersectedTracables.front();
        }
    }

    return lastSelected;
};