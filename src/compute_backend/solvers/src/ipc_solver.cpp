#include "ipc_solver.h"
#include "activate_context.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"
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
    simContainer->GetBufferManager()->addBuffer(NEW_POSITIONS);
    simContainer->GetBufferManager()->addBuffer(EDGES);
    simContainer->GetBufferManager()->addBuffer(INFOS);
    simContainer->GetBufferManager()->addBuffer(MASSES);
    simContainer->GetBufferManager()->addBuffer(PLACEHOLDER1);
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
    Paralell::Copy(NEW_POSITIONS, VELOCITY_BUFFER, numElements, dispatcher);
    Paralell::Subtract(POSITION_BUFFER, VELOCITY_BUFFER, numElements, dispatcher);
    Paralell::Multiply(VELOCITY_BUFFER, 1.0f / stepSettings.deltaTime, numElements, dispatcher);

    // set new positions
    Paralell::Copy(NEW_POSITIONS, POSITION_BUFFER, numElements, dispatcher);

    GpuToCpu();
    

    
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
    int oldElements = simContainer->GetBufferManager()->NumElements(NEW_POSITIONS);

    if(numElements > oldElements){
        simContainer->GetBufferManager()->AppendData(NEW_POSITIONS, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(GRADIENT, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(INERTA_PREDICTION, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(MASSES, std::vector<float>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(PLACEHOLDER1, std::vector<float>(numElements - oldElements));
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

namespace {
    void setupIpc(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig inertaConfig(solver->NumElements());
        inertaConfig.Buffer(solver->POSITION_BUFFER);
        inertaConfig.Buffer(solver->VELOCITY_BUFFER);
        inertaConfig.Buffer(solver->INFOS);
        inertaConfig.Buffer(solver->INERTA_PREDICTION);
        inertaConfig.Buffer(solver->NEW_POSITIONS);
        inertaConfig.Buffer(solver->MASSES);

        inertaConfig.Uniform("deltaTime", stepSettings.deltaTime);
        inertaConfig.Uniform("maxElements", solver->NumElements());

        solver->dispatcher->Dispatch("setup_ipc.comp", inertaConfig);
    }

    void calculateGradient(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig inertaConfig(solver->NumElements());
        inertaConfig.Buffer(solver->POSITION_BUFFER);
        inertaConfig.Buffer(solver->VELOCITY_BUFFER);
        inertaConfig.Buffer(solver->INFOS);
        inertaConfig.Buffer(solver->INERTA_PREDICTION);
        inertaConfig.Buffer(solver->NEW_POSITIONS);
        inertaConfig.Buffer(solver->MASSES);
        inertaConfig.Buffer(solver->GRADIENT);

        inertaConfig.Uniform("deltaTime", stepSettings.deltaTime);
        inertaConfig.Uniform("maxElements", solver->NumElements());
        inertaConfig.Uniform("gravity", float3(0, -9.81, 0));
        inertaConfig.Uniform("boundsMin", stepSettings.bounds.min);
        inertaConfig.Uniform("boundsMax", stepSettings.bounds.max);
        inertaConfig.Uniform("boundaryStiffness", 10000.0f);

        solver->dispatcher->Dispatch("calculate_gradient.comp", inertaConfig);
    }

    void addSpringGradient(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig springConfig(solver->NumEdges());
        springConfig.Buffer(solver->NEW_POSITIONS);
        springConfig.Buffer(solver->INFOS);
        springConfig.Buffer(solver->GRADIENT);
        springConfig.Buffer(solver->EDGES);

        springConfig.Uniform("maxElements", solver->NumEdges());
        springConfig.Uniform("springStiffness", 10000.0f);
        springConfig.Uniform("deltaTime", stepSettings.deltaTime);

        solver->dispatcher->Dispatch("spring_gradient.comp", springConfig);
    }
};

bool IpcSolver::integratePositions(SimulationSettings& stepSettings){

    setupIpc(this, stepSettings);

    int maxIterations = 200;
    int iterations = 0;
    float convergenceEpsilon = 0.0001;
    float alpha = 0.1;

    while(iterations < maxIterations){
        iterations++;
        
        calculateGradient(this, stepSettings);
        addSpringGradient(this, stepSettings);

        float maxGradient = Paralell::MaxLength(GRADIENT, PLACEHOLDER1, NumElements(), dispatcher);
        if(maxGradient < convergenceEpsilon){
            break;
        }

        Paralell::Multiply(GRADIENT, 0.1, NumElements(), dispatcher);
        Paralell::Subtract(GRADIENT, NEW_POSITIONS, NumElements(), dispatcher);

    }

    if(iterations >= maxIterations){
        std::cerr << "Failed to converge" << std::endl;
        return false;
    }

    std::cout << "Iterations done: " << iterations << std::endl;


    return true;
}