#pragma once


class IpcSolver;
class ComputeBufferManager;
class ComputeDispatcher;
class IpcUtils;

class IpcModule{
public:
    IpcModule(IpcSolver* ipcSolver);

    ComputeBufferManager* BufferManager(){ return bm; }
    ComputeDispatcher* Dispatcher(){ return dp; }
    IpcUtils* Utils(){ return ut; }

protected:
    IpcSolver* ipcSolver;


private:
    ComputeBufferManager* bm;
    ComputeDispatcher* dp;
    IpcUtils* ut;
};