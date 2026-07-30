#pragma once


#include "base_interaction.h"
#include "base_widget.h"

class PositionInteraction : public BaseInteraction{

public:

    PositionInteraction(BaseWidget* owningWidget);

    void onInteract(UserInput* input) override;

protected:


};