#pragma once

#include "camera.h"

class InterfaceRenderer
{
public:
    virtual ~InterfaceRenderer() = default;

    virtual bool init() = 0;
    virtual bool render(Camera& camera) = 0;
    virtual void release() = 0;
    virtual bool isInited() = 0;
};