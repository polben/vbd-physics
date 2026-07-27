#pragma once

#include "selection.h"
#include "tracable.h"
#include "user_input.h"


class SelectionDistance : public Selection{

public:
    Tracable* Select(SelectionData& selectionData, UserInput* userInput) final override;
};