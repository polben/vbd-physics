#pragma once

#include "selection.h"


class SelectionClickThrough : public Selection{

public:

    Transform* Select(SelectionData& selectionData, UserInput* userInput) final override;


};