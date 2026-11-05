#pragma once


#include "app.h"
#include "double_math.h"
#include "graphics_data.h"
#include "opengl_context.h"
#include "simulation_interaction.h"
#include "simulation_settings.h"
#include "user_input.h"
#include <memory>
#include <vector>

class FemLoader;
class MeshBinder;
class SolverBase;

class SimulationContainer : public OpenglContext{

public:
    SimulationContainer(Application* app);
    ~SimulationContainer();

    GraphicsData GetGraphicsData();

    void NextFrame(SimulationSettings& stepSettings, const UserInput* input);

    void AddDebugData(GraphicsData& debugData){
        this->debugGraphics.Add(debugData);
    }

    inline static const std::string kTestMeshName = "/home/ben/IPC-main/input/tetMeshes/alien.msh";
    //inline static const std::string kTestMeshName = "/home/ben/IPC-main/input/tetMeshes/sphere1K.msh";
    //inline static const std::string kTestMeshName = "/home/ben/IPC-main/input/tetMeshes/bar-651.msh";
    //inline static const std::string kTestMeshName = "/home/ben/IPC-main/input/tetMeshes/cow_head.msh";
    //inline static const std::string kTestMeshName = "/home/ben/IPC-main/input/tetMeshes/ANSYS1e-3Corner_coarse.msh";
    //inline static const std::string kTestMeshName = "/home/ben/IPC-main/input/tetMeshes/hammer.msh";
    

public:
    

    MeshBinder* GetMeshBinder(){
        return meshBinder.get();
    }

    FemLoader* GetFemLoader(){
        return femLoader.get();
    }

    int GetFrameNumber(){
        return frameNumber;
    }

    
    
protected:
    int contextUpdate(float deltaTime) override { return 0; };

private:

    std::unique_ptr<MeshBinder> meshBinder;
    std::unique_ptr<FemLoader> femLoader;
    std::unique_ptr<SolverBase> solver;
    std::unique_ptr<SimulationInteration> simInteraction;

    std::vector<float3> outPositions;
    std::vector<tetrahedron> outTetras;

private:
    int frameNumber = 0;

    GraphicsData debugGraphics = GraphicsData::Empty;
};