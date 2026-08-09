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

    ActivateContext guard(simContainer);

    ensureBufferSizes();

    int numElements = simContainer->GetNumParticles();

    auto start = std::chrono::high_resolution_clock::now();

    // --------------------------------------------------
    // Inertia prediction
    //
    // x_hat = x_n + v_n * dt
    // --------------------------------------------------

    DispatchConfig predictionConfig(numElements);

    predictionConfig.Buffer(std::string(simContainer->POSITION_BUFFER));
    predictionConfig.Buffer(std::string(simContainer->VELOCITY_BUFFER));
    predictionConfig.Buffer(INERTA_PREDICTION);
    predictionConfig.Buffer(std::string(simContainer->INFO_BUFFER));

    predictionConfig.Uniform("maxElements", numElements);
    predictionConfig.Uniform("deltaTime", stepSettings.deltaTime);

    dispatcher->Dispatch("inerta_prediction.comp", predictionConfig);

    

    int maxIterations = 400;
    float stopEpsilon = 0.00001;
    int iterationNum = 0;

    float sumLengthOfGradient;
    float maxError;

// start position iterate (either inerta prediction or last position // for collision, it needs to be last (valid) position)
    Paralell::Copy(std::string(simContainer->POSITION_BUFFER), POSITION_ITERATE, numElements, dispatcher);

    while(iterationNum < maxIterations){
        iterationNum++;


// inerta gradient (no dt^2)
            DispatchConfig inertiaConfig(numElements);

            inertiaConfig.Buffer(POSITION_ITERATE);
            inertiaConfig.Buffer(std::string(simContainer->INFO_BUFFER));
            inertiaConfig.Buffer(INERTA_PREDICTION);
            inertiaConfig.Buffer(GRADIENT);

            inertiaConfig.Uniform("maxElements", numElements);

            dispatcher->Dispatch("inerta_gradient.comp", inertiaConfig);

// gravity gradient
            DispatchConfig gravityConfig(numElements);

            gravityConfig.Buffer(std::string(simContainer->INFO_BUFFER));
            gravityConfig.Buffer(SCRATCH1);

            gravityConfig.Uniform("maxElements", numElements);
            gravityConfig.Uniform("gravityValue", float3(0, -9.81, 0));

            dispatcher->Dispatch("gravity_gradient.comp", gravityConfig);
            
            Paralell::Multiply(SCRATCH1, stepSettings.deltaTime * stepSettings.deltaTime, numElements, dispatcher);
            Paralell::Add(SCRATCH1, GRADIENT, numElements, dispatcher);

// ground gradient (and other gradients too, like spring and collision, need dt^2)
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


        sumLengthOfGradient = Paralell::SumLength(GRADIENT, SCRATCH1, numElements, dispatcher);
        maxError = Paralell::MaxLength(GRADIENT, SCRATCH1, numElements, dispatcher);
        if(maxError < stopEpsilon){
            break;
        }

        float alpha = 0.1;
        Paralell::Copy(GRADIENT, SCRATCH1, numElements, dispatcher);
        Paralell::Multiply(SCRATCH1, alpha, numElements, dispatcher);
        Paralell::Subtract(SCRATCH1, POSITION_ITERATE, numElements, dispatcher);
        
        
    };

    if(iterationNum >= maxIterations){
        std::cerr << "failed to converge" << std::endl;
        return;
    }

    std::cout << "Iterations done: " << iterationNum << std::endl;
    std::cout << "Potential energy: " << sumLengthOfGradient << std::endl;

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
