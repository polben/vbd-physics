#pragma once


#include <algorithm>
#include <chrono>
#include <limits>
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

    double GrabComputeTime(){
        return computetime;
    }

    double GrabMinComputeTime(){
        return mincompute;
    }

    double GrabMaxComputeTime(){
        return maxcompute;
    }

protected:
    IpcSolver* ipcSolver;

    void startComputeDuration(){
        startTime = std::chrono::steady_clock::now();
    }

    void endComputeDuration(){
        const auto& now = std::chrono::steady_clock::now();
        
        const auto duration =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - startTime);

        updateComputeTime(duration.count());

    }

private:
    void updateComputeTime(double computeSpent){
        computetime += computeSpent;
        mincompute = std::min(computeSpent, mincompute);
        maxcompute = std::max(computeSpent, maxcompute);
    }

private:
    ComputeBufferManager* bm;
    ComputeDispatcher* dp;
    IpcUtils* ut;

    double computetime = 0.0;
    double maxcompute = std::numeric_limits<double>::min();
    double mincompute = std::numeric_limits<double>::max();
    std::chrono::steady_clock::time_point startTime;
};