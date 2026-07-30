#pragma once

#include "selection.h"
#include "tracable.h"


class SelectionClickThrough : public Selection{

public:

    Tracable* Select(SelectionData& selectionData, UserInput* userInput) final override;

private:

    Tracable* lastSelected;
};