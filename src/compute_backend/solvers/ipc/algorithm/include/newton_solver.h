#pragma once


#include "solver_base.h"
#include "solver_module.h"

class NewtonSolver : public IpcModule{
public:
    NewtonSolver(IpcSolver* solver); // take the gradient and hessian builder during the solve


};