#pragma once

#include "selection.h"
#include "transform.h"


class SelectionClickThrough : public Selection{

public:

    Transform* Select(SelectionData& selectionData, UserInput* userInput) final override;

private:

    Transform* lastSelected;
};