#pragma once

#include "editor/input.h"
#include <memory>

class BaseWidget;

class BaseInteraction{

public:
    BaseInteraction();
    ~BaseInteraction();

    virtual void update(Input& input) = 0;

private:
    std::unique_ptr<BaseWidget> widget;
};