#include "ipc_solver.h"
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
    this->simContainer = simContainer;
    this->dispatcher = std::make_unique<ComputeDispatcher>(simContainer, simContainer->GetBufferManager());

    simContainer->GetBufferManager()->addBuffer(SCRATCH1);
    simContainer->GetBufferManager()->addBuffer(SCRATCH2);
    simContainer->GetBufferManager()->addBuffer(SCRATCH3);

    simContainer->GetBufferManager()->addBuffer(INERTA_PREDICTION);
    simContainer->GetBufferManager()->addBuffer(GRADIENT);
    simContainer->GetBufferManager()->addBuffer(POSITION_ITERATE);
}

void IpcSolver::Integrate(SimulationSettings& stepSettings) {

    ensureBufferSizes();

    int numElements = simContainer->GetNumParticles();

    auto start = std::chrono::high_resolution_clock::now();

    // calculate inertia prediction
    // inertia pred = positions
    Paralell::Copy(std::string(simContainer->POSITION_BUFFER), INERTA_PREDICTION, numElements, dispatcher);

    // scratch1 = velocities
    // scratch1 *= dt;
    // inertia pred += scratch1
    Paralell::Copy(std::string(simContainer->VELOCITY_BUFFER), SCRATCH1, numElements, dispatcher);
    Paralell::Multiply(SCRATCH1, stepSettings.deltaTime, numElements, dispatcher);
    Paralell::Add(SCRATCH1, INERTA_PREDICTION, numElements, dispatcher);

    // scratch1 = gravity
    // scratch1 *= dt^2
    // inertia += scratch1
    float3 gravity = float3(0, -9.81, 0);
    Paralell::SetValue(SCRATCH1, gravity, numElements, dispatcher);
    Paralell::Multiply(SCRATCH1, stepSettings.deltaTime * stepSettings.deltaTime, numElements, dispatcher);
    Paralell::Add(SCRATCH1, INERTA_PREDICTION, numElements, dispatcher);

    // start position iterate
    // position iterate = inertia prediction
    Paralell::Copy(std::string(simContainer->POSITION_BUFFER), POSITION_ITERATE, numElements, dispatcher);

    int maxIterations = 300;
    float stopEpsilon = 0.0001;

    float maxError = -1.0;

    // gradient = 0
    Paralell::SetValue(GRADIENT, float3::Zero, numElements, dispatcher);

    int iterationNum = 0;

    do{
        iterationNum++;

        if(iterationNum >= maxIterations){
            std::cerr << "failed to converge" << std::endl;
            return;
        }

        float alpha = 0.1;
        Paralell::Copy(GRADIENT, SCRATCH1, numElements, dispatcher);
        Paralell::Multiply(SCRATCH1, alpha, numElements, dispatcher);
        Paralell::Subtract(SCRATCH1, POSITION_ITERATE, numElements, dispatcher);

            // gradient = 0
            Paralell::SetValue(GRADIENT, float3::Zero, numElements, dispatcher);

            // inerta gradient
            // scratch1 = position iterate
            // scratch1 -= inertia prediction
            // gradient += scratch1 (inertia gradient)
            Paralell::Copy(POSITION_ITERATE, SCRATCH1, numElements, dispatcher);
            Paralell::Subtract(INERTA_PREDICTION, SCRATCH1, numElements, dispatcher);
            Paralell::Add(SCRATCH1, GRADIENT, numElements, dispatcher);

            // ground gradient
            DispatchConfig boundConfig(numElements);

            boundConfig.Buffer(POSITION_ITERATE);
            boundConfig.Buffer(SCRATCH1);

            boundConfig.Uniform("maxElements", numElements);
            boundConfig.Uniform("minBounds", stepSettings.bounds.min);
            //boundConfig.Uniform("maxBounds", stepSettings.bounds.max);
            boundConfig.Uniform("groundStiffness", 10000.0f);
            
            dispatcher->Dispatch("ground_gradient.comp", boundConfig);

            Paralell::Multiply(SCRATCH1, stepSettings.deltaTime * stepSettings.deltaTime, numElements, dispatcher);
            Paralell::Add(SCRATCH1, GRADIENT, numElements, dispatcher);

            // spring gradient
            int numSprings = simContainer->GetBufferManager()->NumElements(std::string(simContainer->DISTANCE_BUFFER));
            
            Paralell::SetValue(SCRATCH1, float3::Zero, numElements, dispatcher);
            
            DispatchConfig springConfig(numSprings);

            springConfig.Buffer(POSITION_ITERATE);
            springConfig.Buffer(std::string(simContainer->INFO_BUFFER));
            springConfig.Buffer(SCRATCH1);
            springConfig.Buffer(std::string(simContainer->DISTANCE_BUFFER));

            springConfig.Uniform("maxElements", numSprings);
            springConfig.Uniform("springStiffness", 10000.0f);
            
            dispatcher->Dispatch("spring_gradient.comp", springConfig);

            Paralell::Multiply(SCRATCH1, stepSettings.deltaTime * stepSettings.deltaTime, numElements, dispatcher);
            Paralell::Add(SCRATCH1, GRADIENT, numElements, dispatcher);


        // gradient descent step
        std::vector<float3> gradient;
        simContainer->GetBufferManager()->getData(GRADIENT, gradient);

        maxError = -1;
        for(int i = 0; i < gradient.size(); i++){
            float gLen = float3::length(gradient[i]);
            if(gLen > maxError){
                maxError = gLen;
            }
        }
        
    }while(maxError > stopEpsilon);

    std::cout << "Iterations done: " << iterationNum << std::endl;

    // reconstruct velocity
    Paralell::Copy(POSITION_ITERATE, SCRATCH1, numElements, dispatcher);
    Paralell::Subtract(std::string(simContainer->POSITION_BUFFER), SCRATCH1, numElements, dispatcher);
    Paralell::Multiply(SCRATCH1, 1.0 / stepSettings.deltaTime, numElements, dispatcher);
    Paralell::Copy(SCRATCH1, std::string(simContainer->VELOCITY_BUFFER), numElements, dispatcher);
    
    // set new positions
    Paralell::Copy(POSITION_ITERATE, std::string(simContainer->POSITION_BUFFER), numElements, dispatcher);


    auto end = std::chrono::high_resolution_clock::now();

    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(
        end - start
    );

    //std::cout << "Took: " << duration.count() << " ms\n";

}

void IpcSolver::ensureBufferSizes(){
    int numPositions = simContainer->GetNumParticles();

    expandIfNeeded(SCRATCH1, numPositions);
    expandIfNeeded(SCRATCH2, numPositions);
    expandIfNeeded(SCRATCH3, numPositions);

    expandIfNeeded(GRADIENT, numPositions);
    expandIfNeeded(INERTA_PREDICTION, numPositions);
    expandIfNeeded(POSITION_ITERATE, numPositions);
}

void IpcSolver::expandIfNeeded(std::string& bufferName, int maxValue){
    int numElements = simContainer->GetBufferManager()->NumElements(bufferName);
    if(maxValue > numElements){
        simContainer->GetBufferManager()->AppendData(bufferName, std::vector<float3>(maxValue - numElements));
    }
}
