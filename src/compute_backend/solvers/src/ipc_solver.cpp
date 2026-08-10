#include "ipc_solver.h"
#include "activate_context.h"
#include "color_utils.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"
#include "graphics_data.h"
#include "parallel_math.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>



IpcSolver::IpcSolver(SimulationContainer* simContainer) : SolverBase(simContainer){
    ActivateContext guard(simContainer);

    
    this->simContainer = simContainer;
    this->dispatcher = std::make_unique<ComputeDispatcher>(simContainer, simContainer->GetBufferManager());

    simContainer->GetBufferManager()->addBuffer(POSITION_BUFFER);
    simContainer->GetBufferManager()->addBuffer(VELOCITY_BUFFER);
    simContainer->GetBufferManager()->addBuffer(INERTA_PREDICTION);
    simContainer->GetBufferManager()->addBuffer(GRADIENT);
    simContainer->GetBufferManager()->addBuffer(POSITION_ITERATE);
    simContainer->GetBufferManager()->addBuffer(EDGES);
    simContainer->GetBufferManager()->addBuffer(INFOS);
    simContainer->GetBufferManager()->addBuffer(MASSES);
    simContainer->GetBufferManager()->addBuffer(PLACEHOLDER1);
    simContainer->GetBufferManager()->addBuffer(DISTANCES);
    simContainer->GetBufferManager()->addBuffer(CLOSEST_POINTS);
    simContainer->GetBufferManager()->addBuffer(TRIAL_POSITIONS);
    simContainer->GetBufferManager()->addBuffer(TOIs);
}

void IpcSolver::Integrate(SimulationSettings& stepSettings) {
    ActivateContext guard(simContainer);


    CpuToGpu();
    
    int numElements = NumElements();


    // Calculate new positions
    if(!integratePositions(stepSettings)){
        return;
    }



    // reconstruct new velocity
    Paralell::Copy(POSITION_ITERATE, VELOCITY_BUFFER, numElements, dispatcher);
    Paralell::Subtract(POSITION_BUFFER, VELOCITY_BUFFER, numElements, dispatcher);
    Paralell::Multiply(VELOCITY_BUFFER, 1.0f / stepSettings.deltaTime, numElements, dispatcher);

    // set new positions
    Paralell::Copy(POSITION_ITERATE, POSITION_BUFFER, numElements, dispatcher);

    GpuToCpu();
    
    
}




namespace {
    void setupIpc(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig inertaConfig(solver->NumElements());
        inertaConfig.Buffer(solver->POSITION_BUFFER);
        inertaConfig.Buffer(solver->VELOCITY_BUFFER);
        inertaConfig.Buffer(solver->INFOS);
        inertaConfig.Buffer(solver->INERTA_PREDICTION);
        inertaConfig.Buffer(solver->POSITION_ITERATE);
        inertaConfig.Buffer(solver->MASSES);

        inertaConfig.Uniform("deltaTime", stepSettings.deltaTime);
        inertaConfig.Uniform("maxElements", solver->NumElements());

        solver->dispatcher->Dispatch("setup_ipc.comp", inertaConfig);
    }

    void addGravityInerta(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig inertaConfig(solver->NumElements());
        inertaConfig.Buffer(solver->POSITION_BUFFER);
        inertaConfig.Buffer(solver->VELOCITY_BUFFER);
        inertaConfig.Buffer(solver->INFOS);
        inertaConfig.Buffer(solver->INERTA_PREDICTION);
        inertaConfig.Buffer(solver->POSITION_ITERATE);
        inertaConfig.Buffer(solver->MASSES);
        inertaConfig.Buffer(solver->GRADIENT);

        inertaConfig.Uniform("deltaTime", stepSettings.deltaTime);
        inertaConfig.Uniform("maxElements", solver->NumElements());
        inertaConfig.Uniform("gravity", float3(0, -9.81, 0));

        solver->dispatcher->Dispatch("gravity_inerta.comp", inertaConfig);
    }

    void addSpringGradient(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig springConfig(solver->NumEdges());
        springConfig.Buffer(solver->POSITION_ITERATE);
        springConfig.Buffer(solver->INFOS);
        springConfig.Buffer(solver->GRADIENT);
        springConfig.Buffer(solver->EDGES);

        springConfig.Uniform("maxElements", solver->NumEdges());
        springConfig.Uniform("springStiffness", 10000.0f);
        springConfig.Uniform("deltaTime", stepSettings.deltaTime);

        solver->dispatcher->Dispatch("spring_gradient.comp", springConfig);
    }

    void vertexBarrier(IpcSolver* solver, SimulationSettings& stepSettings, float barrierSize){
        DispatchConfig vertexWallConfig(solver->NumElements());
        vertexWallConfig.Buffer(solver->POSITION_ITERATE);
        vertexWallConfig.Buffer(solver->DISTANCES);
        vertexWallConfig.Buffer(solver->CLOSEST_POINTS);
        vertexWallConfig.Buffer(solver->GRADIENT);

        vertexWallConfig.Uniform("maxElements", solver->NumElements());
        vertexWallConfig.Uniform("dHat", barrierSize);

        solver->dispatcher->Dispatch("vertex_barrier.comp", vertexWallConfig);
    }

    void vertexTriangleBarrier(IpcSolver* solver, SimulationSettings& stepSettings){

    }

    void edgeEdgeBarrier(IpcSolver* solver, SimulationSettings& stepSettings){

    }

    void addBarrierGradient(IpcSolver* solver, SimulationSettings& stepSettings, float barrierSize){
        vertexBarrier(solver, stepSettings, barrierSize);
    }

    

    float TOIVertexTriangle(IpcSolver* solver, SimulationSettings& stepSettings){

        return 1;
    }

    float TOIEdgeEdge(IpcSolver* solver, SimulationSettings& stepSettings){

        return 1;
    }

    

    void closestPointVertex(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig vertexDistanceField(solver->NumElements());
        vertexDistanceField.Buffer(solver->POSITION_ITERATE);
        vertexDistanceField.Buffer(solver->DISTANCES);
        vertexDistanceField.Buffer(solver->CLOSEST_POINTS);

        vertexDistanceField.Uniform("maxVertices", solver->NumElements());
        vertexDistanceField.Uniform("minBounds", stepSettings.bounds.min);
        vertexDistanceField.Uniform("maxBounds", stepSettings.bounds.max);

        solver->dispatcher->Dispatch("vertex_closest_point.comp", vertexDistanceField);
    }

    float vertexTOI(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig vertexTOIConfig(solver->NumElements());
        vertexTOIConfig.Buffer(solver->TRIAL_POSITIONS);
        vertexTOIConfig.Buffer(solver->POSITION_ITERATE);
        vertexTOIConfig.Buffer(solver->TOIs);

        vertexTOIConfig.Uniform("maxElements", solver->NumElements());
        vertexTOIConfig.Uniform("minBounds", stepSettings.bounds.min);
        vertexTOIConfig.Uniform("maxBounds", stepSettings.bounds.max);

        solver->dispatcher->Dispatch("vertex_wall_toi.comp", vertexTOIConfig);

        float boundaryTOI = Paralell::Min(solver->TOIs, solver->PLACEHOLDER1, solver->NumElements(), solver->dispatcher);
    
        return boundaryTOI;
    }

    float safeStepSize(IpcSolver* solver, SimulationSettings& stepSettings){

        float vertexImpact = vertexTOI(solver, stepSettings);
        float edgeImpact = 1;


        return std::min(vertexImpact, edgeImpact);
    }
};

bool IpcSolver::integratePositions(SimulationSettings& stepSettings){

    setupIpc(this, stepSettings);

    int maxIterations = 200;
    int iterations = 0;
    float convergenceEpsilon = 0.0001;
    float alpha = 0.1;
    float barrierThickness = 0.1;

    auto start = std::chrono::system_clock::now();
  

    while(iterations < maxIterations){
        iterations++;
        
        Paralell::SetValue(GRADIENT, float3::Zero, NumElements(), dispatcher);

        addGravityInerta(this, stepSettings);
        addSpringGradient(this, stepSettings);

        closestPointVertex(this, stepSettings);

        addBarrierGradient(this, stepSettings, barrierThickness);


        float maxGradient = Paralell::MaxLength(GRADIENT, PLACEHOLDER1, NumElements(), dispatcher);
        if(maxGradient < convergenceEpsilon){
            break;
        }

        Paralell::Copy(GRADIENT, TRIAL_POSITIONS, NumElements(), dispatcher);
        Paralell::Multiply(TRIAL_POSITIONS, -alpha, NumElements(), dispatcher);
        Paralell::Add(POSITION_ITERATE, TRIAL_POSITIONS, NumElements(), dispatcher);


        float minTOI = safeStepSize(this, stepSettings);

       
        if(minTOI < 1.0f){
            Paralell::Multiply(GRADIENT, alpha * minTOI * 0.99f, NumElements(), dispatcher);
            Paralell::Subtract(GRADIENT, POSITION_ITERATE, NumElements(), dispatcher);
        
            break;
        }else{
            Paralell::Copy(TRIAL_POSITIONS, POSITION_ITERATE, NumElements(), dispatcher);
        }


    }


    auto end = std::chrono::system_clock::now();

    std::chrono::duration<double> elapsed_seconds = end - start;

    // std::cout << elapsed_seconds.count() << std::endl;

    if(iterations >= maxIterations){
        std::cerr << "Failed to converge" << std::endl;
        return false;
    }

    std::cout << "Iterations done: " << iterations << std::endl;


    return true;
}


namespace{
    void toEigen(
        Eigen::MatrixXf& buffer,
        const std::vector<float3>& values)
    {
        assert(sizeof(float3) == 3 * sizeof(float));

        Eigen::Map<
            const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>
        > mapped(
            reinterpret_cast<const float*>(values.data()),
            values.size(),
            3
        );

        buffer = mapped;
    }

    void fromEigen(
        const Eigen::MatrixXf& buffer,
        std::vector<float3>& values)
    {
        assert(sizeof(float3) == 3 * sizeof(float));

        values.resize(buffer.rows());

        if (buffer.rows() == 0)
            return;

        Eigen::Map<
            Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor>
        > mapped(
            reinterpret_cast<float*>(values.data()),
            buffer.rows(),
            3
        );

        mapped = buffer;
    }
}

void IpcSolver::CpuToGpu(){
    const std::vector<float3>& positions = simContainer->GetPositions();
    simContainer->GetBufferManager()->setData(POSITION_BUFFER, positions);

    const std::vector<float3>& velocities = simContainer->GetVelocities();
    simContainer->GetBufferManager()->setData(VELOCITY_BUFFER, velocities);

    const std::vector<particleinfo>& infos = simContainer->GetInfos();
    simContainer->GetBufferManager()->setData(INFOS, infos);

    const std::vector<distanceconstraint>& edges = simContainer->GetEdges();
    simContainer->GetBufferManager()->setData(EDGES, edges);

    int numElements = positions.size();
    int oldElements = simContainer->GetBufferManager()->NumElements(POSITION_ITERATE);

    if(numElements > oldElements){
        simContainer->GetBufferManager()->AppendData(POSITION_ITERATE, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(GRADIENT, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(INERTA_PREDICTION, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(MASSES, std::vector<float>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(PLACEHOLDER1, std::vector<float>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(DISTANCES, std::vector<float>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(TOIs, std::vector<float>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(TRIAL_POSITIONS, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(CLOSEST_POINTS, std::vector<float3>(numElements - oldElements));
    }

}

void IpcSolver::GpuToCpu(){
    std::vector<float3> newPositions;
    simContainer->GetBufferManager()->getData(POSITION_BUFFER, newPositions);
    simContainer->SetPositions(newPositions);


    std::vector<float3> newVelocities;
    simContainer->GetBufferManager()->getData(VELOCITY_BUFFER, newVelocities);
    simContainer->SetVelocities(newVelocities);
}