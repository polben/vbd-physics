#pragma once

#include "selection.h"
#include "user_input.h"


class SelectionDistance : public Selection{

public:
    Transform* Select(SelectionData& selectionData, UserInput* userInput) final override;
};