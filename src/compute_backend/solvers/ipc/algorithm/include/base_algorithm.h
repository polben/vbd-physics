#pragma once


#include "compute_dispatcher.h"
#include <memory>

class BaseAlgorithm{
public:
    BaseAlgorithm(ComputeDispatcher*  dispatcher);

protected:
    ComputeDispatcher* Dispatcher(){ return dispatcher; }

private:
    ComputeDispatcher* dispatcher;
};