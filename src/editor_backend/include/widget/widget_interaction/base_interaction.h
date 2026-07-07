#pragma once

#include "editor/input.h"

class BaseWidget;

class BaseInteraction{

public:
    BaseInteraction();

    virtual void update(Input& input) = 0;

private:

};