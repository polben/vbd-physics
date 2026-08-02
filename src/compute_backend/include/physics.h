#pragma once

#include "compute_buffer_manager.h"
#include "activate_context.h"
#include "compute_shader.h"
#include "fem_binder.h"
#include "fem_data.h"
#include "opengl_context.h"
#include "scalars_math.h"

#include <memory>
#include <vector>

#include "mesh_widget.h"
#include "simulation_settings.h"

class Editor;

class Physics : public OpenglContext
{
private:
    std::unique_ptr<ComputeShader> gravityShader;
    std::unique_ptr<ComputeShader> integratePositionsShader;
    std::unique_ptr<ComputeShader> boundsConstraintShader;
    std::unique_ptr<ComputeShader> particleCollisionShader;
    std::unique_ptr<ComputeShader> distanceShader;
    std::unique_ptr<ComputeShader> zeroDeltaShader;
    std::unique_ptr<ComputeShader> collapseDeltaShader;
    std::unique_ptr<ComputeShader> collisionVelocityOverlap;
    
    std::unique_ptr<ComputeShader> gravityForceShader;
    std::unique_ptr<ComputeShader> intergratePositionForceShader;
    std::unique_ptr<ComputeShader> zeroForcesShader;
    std::unique_ptr<ComputeShader> groundForceShader;
    std::unique_ptr<ComputeShader> springForceShader;
    std::unique_ptr<ComputeShader> addDeltaToForceShader;

    std::vector<bodyid> managedBodies;

    ComputeBufferManager bufferManager;

    std::unique_ptr<FemBinder> femBinder;

public:

    // Logic
    Physics(Application* app, Editor* editor);

    bool progress();

    bool NewFrame();
    
    int contextUpdate(float deltaTime) override {return 0; };

    bool AddBody(FemData& data, MeshWidget* meshWidget = nullptr);

    // Accessors
    int GetBodyCount();

    std::vector<bodyid>& GetManagedBodies();

    int getTotalParticleCount() const;

    std::vector<float3> getPositions();

    std::vector<float3> getVelocities();

    std::vector<particleinfo> GetInfos();

    GraphicsData GetGraphics();

    FemBinder* GetFemBinder(){
        return femBinder.get();
    }

    SimulationSettings* GetGlobalSettings(){
        return &simSettings;
    }

    Editor* GetEditorPointer(){
        return editorPointer;
    }
    
    void SetGlobalSettings(SimulationSettings& simSettings){
        this->simSettings = simSettings;
    }

    int GetFrameNumber(){
        return frameNumber;
    }

    
private:
    bool validateFrameSettings(SimulationSettings& simSettings);

    void calculateForces(SimulationSettings* settings);
    void integrate(SimulationSettings* settings);
    void zeroForces();
    void collapseForceDeltas();

    void gravity(SimulationSettings* settings);
    void ground(SimulationSettings* settings);
    void spring(SimulationSettings* settings);

private:
    int frameNumber = 1;
    SimulationSettings simSettings;
    Editor* editorPointer; 
};