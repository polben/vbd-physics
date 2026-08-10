#pragma once


#include "app.h"
#include "compute_buffer_manager.h"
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

    void AddDebugData(GraphicsData& debugData){
        this->debugGraphics.Add(debugData);
    }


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

    static constexpr std::string_view POSITION_BUFFER = "positions";
    static constexpr std::string_view VELOCITY_BUFFER = "velocities";
    static constexpr std::string_view INFO_BUFFER    = "particleInfos";
    static constexpr std::string_view DISTANCE_BUFFER    = "distanceConstraints";

    const std::vector<float3>& GetPositions() const;
    const std::vector<float3>& GetVelocities();
    const std::vector<distanceconstraint>& GetEdges();
    const std::vector<particleinfo>& GetInfos();

    void AppendPositions(std::vector<float3>& newPositions);
    void AppendVelocities(std::vector<float3>& newVelocities);
    void AppendEdges(std::vector<distanceconstraint>& newEdges);
    void AppendInfos(std::vector<particleinfo>& newInfos);

    void SetPositions(std::vector<float3>& newPositions);
    void SetVelocities(std::vector<float3>& newVelocities);
    void SetEdges(std::vector<distanceconstraint>& newEdges);
    void SetInfos(std::vector<particleinfo>& newInfos);

    std::vector<float3>& WritablePositions();
    std::vector<float3>& WritableVelocities();
    
protected:
    int contextUpdate(float deltaTime) override {return 0; };

private:

    std::unique_ptr<MeshBinder> meshBinder;
    std::unique_ptr<FemLoader> femLoader;
    std::unique_ptr<SolverBase> solver;
    std::unique_ptr<ComputeBufferManager> bufferManager;

private:

    std::vector<bodyid> loadedBodies;
    std::vector<float3> positions;
    std::vector<float3> velocities;
    std::vector<distanceconstraint> edges;
    std::vector<particleinfo> infos;

    int frameNumber = 0;

    GraphicsData debugGraphics = GraphicsData::Empty;
};