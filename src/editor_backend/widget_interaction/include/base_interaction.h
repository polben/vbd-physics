#pragma once

#include "user_input.h"
#include <memory>

class BaseWidget;

class BaseInteraction{

public:
    BaseInteraction();
    ~BaseInteraction();

    virtual void update(UserInput* input) = 0;

private:
    std::unique_ptr<BaseWidget> widget;
};