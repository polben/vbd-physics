#include "selection_distance.h"

#include "algorithm_utils.h"
#include "selection.h"
#include "user_input.h"


Tracable* SelectionDistance::Select(SelectionData& selectionData, UserInput* userInput) {

    AlgorithmUtils::Sort(selectionData.intersectionDistances, 
        [&](int a, int b){
            return selectionData.intersectionDistances[a] < selectionData.intersectionDistances[b];
        },
        selectionData.intersectionNormals,
        selectionData.intersectionPoints,
        selectionData.intersectedTracables
    );

    if(selectionData.intersectedTracables.empty()){
        return nullptr;
    }

    return selectionData.intersectedTracables.front();
};