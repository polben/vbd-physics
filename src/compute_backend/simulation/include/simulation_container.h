#pragma once


#include "app.h"
#include "compute_buffer_manager.h"
#include "compute_operator.h"
#include "graphics_data.h"
#include "opengl_context.h"
#include "scalars_math.h"
#include "simulation_settings.h"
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

    void NextFrame(SimulationSettings& stepSettings);



public:
    ComputeBufferManager* GetBufferManager(){
        return bufferManager.get();
    }

    MeshBinder* GetMeshBinder(){
        return meshBinder.get();
    }

    FemLoader* GetFemLoader(){
        return femLoader.get();
    }

    int GetFrameNumber(){
        return frameNumber;
    }

    std::vector<bodyid>& GetLoadedBodies(){
        return loadedBodies;
    }

    int GetNumParticles(){
        return bufferManager->NumElements(std::string(POSITION_BUFFER));
    }

    std::vector<float3> GetGradients();

    static constexpr std::string_view POSITION_BUFFER = "positions";
    static constexpr std::string_view VELOCITY_BUFFER = "velocities";
    static constexpr std::string_view INFO_BUFFER    = "particleInfos";
    static constexpr std::string_view DISTANCE_BUFFER    = "distanceConstraints";
    static constexpr std::string_view GRADIENT_BUFFER    = "gradients";

    std::vector<float3> GetPositions();
    std::vector<distanceconstraint> GetEdges();
    std::vector<particleinfo> GetInfos();

    
protected:
    int contextUpdate(float deltaTime) override {return 0; };

private:

    std::unique_ptr<MeshBinder> meshBinder;
    std::unique_ptr<FemLoader> femLoader;
    std::unique_ptr<SolverBase> solver;
    std::unique_ptr<ComputeBufferManager> bufferManager;

    std::vector<bodyid> loadedBodies;

    int frameNumber = 0;
};