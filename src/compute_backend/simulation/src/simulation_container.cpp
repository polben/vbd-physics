#include "simulation_container.h"
#include "activate_context.h"
#include "app.h"
#include "color_utils.h"
#include "double_math.h"
#include "fem_loader.h"
#include "fem_loader.h"
#include "graphics_data.h"
#include "ipc_solver.h"
#include "logging.h"
#include "mesh_binder.h"
#include "opengl_context.h"
#include "scalars_math.h"
#include "simulation_interaction.h"
#include "user_input.h"
#include <memory>
#include <vector>



SimulationContainer::SimulationContainer(Application* app) : OpenglContext(app){
    
    solver = std::make_unique<IpcSolver>(this);
    meshBinder = std::make_unique<MeshBinder>(solver.get());
    femLoader = std::make_unique<FemLoader>(solver.get());
    simInteraction = std::make_unique<SimulationInteration>(solver.get());
    
}

SimulationContainer::~SimulationContainer(){

}

// -1 for infinite
int maxSteps = 100;


void SimulationContainer::NextFrame(SimulationSettings& stepSettings, const UserInput* userInput){
    frameNumber++;

    static bool finished = false;

    if(frameNumber == maxSteps) {
        std::cout << "Processing last frame" << std::endl;
    }

    if(frameNumber > maxSteps && maxSteps > 0){
        IpcSolver* ipcSolver = dynamic_cast<IpcSolver*>(solver.get());
        if(ipcSolver != nullptr && !finished){
            LOG_DEBUG() << "[SimulationContainer::NextFrame] Solver compute stats";
            ipcSolver->printModuleInformation(true);
            ipcSolver->printDispatchInformation(true);
            finished = true;
        }
        return;
    }

    simInteraction->Interact(userInput, &debugGraphics);

    ActivateContext guard(this);
    solver->Integrate(stepSettings, &debugGraphics);

    debugGraphics.Add(Graphics::Box(stepSettings.bounds.min, stepSettings.bounds.max, Colors::Gray));
    
}


GraphicsData SimulationContainer::GetGraphicsData(){
    GraphicsData simulationVisuals = GraphicsData::Empty;

    solver->GetPositions(outPositions);

    bool showEdges = false;
    if(showEdges){
        std::vector<edge> edges;
        solver->bufferManager->getData(solver->EDGES, edges);

        for(const edge& e : edges){
            debugGraphics.addLine(outPositions[e.a], outPositions[e.b], Colors::White);
        }
    }

    bool showTriangles = true;
    if(showTriangles){
        static std::vector<triangle> triangles;
        solver->bufferManager->getData(solver->TRIANGLES, triangles);

        for(const triangle& t : triangles){
            float3 v1 = float3(outPositions[t.a].x, outPositions[t.a].y, outPositions[t.a].z);
            float3 v2 = float3(outPositions[t.b].x, outPositions[t.b].y, outPositions[t.b].z);
            float3 v3 = float3(outPositions[t.c].x, outPositions[t.c].y, outPositions[t.c].z);

            debugGraphics.addTriange(v1, v2, v3, Colors::Green);
        }
    }

    if(debugGraphics.hasData()){
        simulationVisuals.Add(debugGraphics);
        //std::cout << "debug data is not cleared" << std::endl;
        if(frameNumber < maxSteps || maxSteps < 0){
            debugGraphics.dropData();
        }
    }

    // std::cout << "positions:" << outPositions.size() << std::endl;

    /*for(const bodyid& bodyid : solver->GetLoadedBodies()){
        meshBinder->Deform(bodyid, outPositions, &simulationVisuals);
    }*/

    bool showTetras = false;

    if(showTetras){
        solver->GrabTetrahedron(outTetras);
        solver->GetPositions(outPositions);

        for(const auto& tet : outTetras){

            float3 v0 = outPositions[tet.v0];
            float3 v1 = outPositions[tet.v1];
            float3 v2 = outPositions[tet.v2];
            float3 v3 = outPositions[tet.v3];

            simulationVisuals.addLine(v0, v1, Colors::Blue);
            simulationVisuals.addLine(v1, v2, Colors::Blue);
            simulationVisuals.addLine(v2, v0, Colors::Blue);
            simulationVisuals.addLine(v3, v0, Colors::Blue);
            simulationVisuals.addLine(v3, v1, Colors::Blue);
            simulationVisuals.addLine(v3, v2, Colors::Blue);

            float3 dx = float3(1.3, 0, 0);
            simulationVisuals.addLine(v0 + dx, v1 + dx, Colors::Blue);
            simulationVisuals.addLine(v1 + dx, v2 + dx, Colors::Blue);
            simulationVisuals.addLine(v2 + dx, v0 + dx, Colors::Blue);
            simulationVisuals.addLine(v3 + dx, v0 + dx, Colors::Blue);
            simulationVisuals.addLine(v3 + dx, v1 + dx, Colors::Blue);
            simulationVisuals.addLine(v3 + dx, v2 + dx, Colors::Blue);

        }
    }

    return simulationVisuals;
}