#include "selection_distance.h"

#include "algorithm_utils.h"
#include "selection.h"
#include "user_input.h"


Transform* SelectionDistance::Select(SelectionData& selectionData, UserInput* userInput) {

    AlgorithmUtils::Sort(selectionData.intersectionDistances, 
        selectionData.intersectionNormals,
        selectionData.intersectionPoints,
        selectionData.intersectedTransforms
    );

    if(selectionData.intersectedTransforms.empty()){
        return nullptr;
    }

    return selectionData.intersectedTransforms.front();
};