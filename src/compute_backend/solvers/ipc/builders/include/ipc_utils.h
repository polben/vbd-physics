#pragma once


#include "simulation_settings.h"
#include "solver_module.h"
#include <string>

class IpcSolver;

class IpcUtils : public IpcModule{
public: 
    IpcUtils(IpcSolver* solver);

    /*
        Initializes X to current positions
    */
    void InitTimestep(const std::string& X0, const std::string& INFOS);
    void FinishTimestep(const std::string& X0, const std::string& X, const std::string& V0, const std::string& INFOS, const SimulationSettings& stepSettings);

public:
    const std::string& GetX(){
        return X;
    }

    const std::string& GetM(){
        return M;
    }
    
private:
    const std::string X = "intermediatePositionsX";
    const std::string M = "nodalMassesIpcUtils";

};