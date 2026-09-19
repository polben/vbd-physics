#pragma once


class IpcSolver;

class IpcModule{
public:
    IpcModule(IpcSolver* ipcSolver);


protected:
    IpcSolver* ipcSolver;

};