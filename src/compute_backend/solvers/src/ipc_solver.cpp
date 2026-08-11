#include "ipc_solver.h"
#include "activate_context.h"
#include "color_utils.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"
#include "graphics_data.h"
#include "opengl_context.h"
#include "parallel_math.h"
#include "scalars_math.h"
#include "simulation_container.h"
#include "simulation_settings.h"
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/SparseCholesky>



IpcSolver::IpcSolver(OpenglContext* computeContext) : SolverBase(computeContext){
    ActivateContext guard(computeContext);

    
    this->dispatcher = std::make_unique<ComputeDispatcher>(computeContext, bufferManager.get());

    bufferManager->addBuffer(INERTA_PREDICTION);
    bufferManager->addBuffer(GRADIENT);
    bufferManager->addBuffer(POSITION_ITERATE);
    bufferManager->addBuffer(MASSES);
    bufferManager->addBuffer(PLACEHOLDER_FLOAT1);
    bufferManager->addBuffer(PLACEHOLDER_FLOAT3);
    bufferManager->addBuffer(CLOSEST_POINTS);
    bufferManager->addBuffer(TRIAL_POSITIONS);
    bufferManager->addBuffer(TOIs);
    bufferManager->addBuffer(DELTA_POSITION);
    bufferManager->addBuffer(CG_RESIDUAL);
    bufferManager->addBuffer(CG_DIRECTION);
    bufferManager->addBuffer(CG_HESSIAN_AP);
    bufferManager->addBuffer(CLOSEST_DISTANCE);
}

void IpcSolver::Integrate(SimulationSettings& stepSettings) {
    ActivateContext guard(computeContext);


    enusreBufferSize();
    
    int numVertices = NumVertices();


    // Calculate new positions
    if(!integratePositions(stepSettings)){
        return;
    }



    // reconstruct new velocity
    Paralell::Copy(POSITION_ITERATE, VELOCITY, numVertices, dispatcher);
    Paralell::Subtract(POSITION, VELOCITY, numVertices, dispatcher);
    Paralell::Multiply(VELOCITY, 1.0f / stepSettings.deltaTime, numVertices, dispatcher);

    // set new positions
    Paralell::Copy(POSITION_ITERATE, POSITION, numVertices, dispatcher);

    
    
}




namespace {
    void setupIpc(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig inertaConfig(solver->NumVertices());
        inertaConfig.Buffer(solver->POSITION);
        inertaConfig.Buffer(solver->VELOCITY);
        inertaConfig.Buffer(solver->INFO);
        inertaConfig.Buffer(solver->INERTA_PREDICTION);
        inertaConfig.Buffer(solver->POSITION_ITERATE);
        inertaConfig.Buffer(solver->MASSES);

        inertaConfig.Uniform("deltaTime", stepSettings.deltaTime);
        inertaConfig.Uniform("maxElements", solver->NumVertices());

        solver->dispatcher->Dispatch("setup_ipc.comp", inertaConfig);
    }

    void addGravityInertaGradient(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig inertaConfig(solver->NumVertices());
        inertaConfig.Buffer(solver->POSITION);
        inertaConfig.Buffer(solver->VELOCITY);
        inertaConfig.Buffer(solver->INFO);
        inertaConfig.Buffer(solver->INERTA_PREDICTION);
        inertaConfig.Buffer(solver->POSITION_ITERATE);
        inertaConfig.Buffer(solver->MASSES);
        inertaConfig.Buffer(solver->GRADIENT);

        inertaConfig.Uniform("deltaTime", stepSettings.deltaTime);
        inertaConfig.Uniform("maxElements", solver->NumVertices());
        inertaConfig.Uniform("gravity", float3(0, -9.81, 0));

        solver->dispatcher->Dispatch("gravity_inerta.comp", inertaConfig);
    }

    void addSpringGradient(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig springConfig(solver->NumDistances());
        springConfig.Buffer(solver->POSITION_ITERATE);
        springConfig.Buffer(solver->INFO);
        springConfig.Buffer(solver->GRADIENT);
        springConfig.Buffer(solver->DISTANCE);

        springConfig.Uniform("maxElements", solver->NumDistances());
        springConfig.Uniform("springStiffness", 10000.0f);
        springConfig.Uniform("deltaTime", stepSettings.deltaTime);

        solver->dispatcher->Dispatch("spring_gradient.comp", springConfig);
    }

    void vertexBarrier(IpcSolver* solver, SimulationSettings& stepSettings, float barrierSize){
        DispatchConfig vertexWallConfig(solver->NumVertices());
        vertexWallConfig.Buffer(solver->POSITION_ITERATE);
        vertexWallConfig.Buffer(solver->CLOSEST_DISTANCE);
        vertexWallConfig.Buffer(solver->CLOSEST_POINTS);
        vertexWallConfig.Buffer(solver->GRADIENT);

        vertexWallConfig.Uniform("maxElements", solver->NumVertices());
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
        DispatchConfig vertexDistanceField(solver->NumVertices());
        vertexDistanceField.Buffer(solver->POSITION_ITERATE);
        vertexDistanceField.Buffer(solver->CLOSEST_DISTANCE);
        vertexDistanceField.Buffer(solver->CLOSEST_POINTS);

        vertexDistanceField.Uniform("maxVertices", solver->NumVertices());
        vertexDistanceField.Uniform("minBounds", stepSettings.bounds.min);
        vertexDistanceField.Uniform("maxBounds", stepSettings.bounds.max);

        solver->dispatcher->Dispatch("vertex_closest_point.comp", vertexDistanceField);
    }

    float vertexTOI(IpcSolver* solver, SimulationSettings& stepSettings){
        DispatchConfig vertexTOIConfig(solver->NumVertices());
        vertexTOIConfig.Buffer(solver->TRIAL_POSITIONS);
        vertexTOIConfig.Buffer(solver->POSITION_ITERATE);
        vertexTOIConfig.Buffer(solver->TOIs);

        vertexTOIConfig.Uniform("maxElements", solver->NumVertices());
        vertexTOIConfig.Uniform("minBounds", stepSettings.bounds.min);
        vertexTOIConfig.Uniform("maxBounds", stepSettings.bounds.max);

        solver->dispatcher->Dispatch("vertex_wall_toi.comp", vertexTOIConfig);

        float boundaryTOI = Paralell::Min(solver->TOIs, solver->PLACEHOLDER_FLOAT1, solver->NumVertices(), solver->dispatcher);
    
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

    int maxIterations = 100;
    int iterations = 0;
    float convergenceEpsilon = 0.0001;
    float alpha = 0.1;
    float barrierThickness = 0.1;

    auto start = std::chrono::system_clock::now();
  

    while(iterations < maxIterations){
        iterations++;
        
        Paralell::SetValue(GRADIENT, float3::Zero, NumVertices(), dispatcher);

        addGravityInertaGradient(this, stepSettings);
        addSpringGradient(this, stepSettings);

        closestPointVertex(this, stepSettings);

        addBarrierGradient(this, stepSettings, barrierThickness);

        // gradient calculated
        float maxGradient = Paralell::MaxLength(GRADIENT, PLACEHOLDER_FLOAT1, NumVertices(), dispatcher);
        if(maxGradient < convergenceEpsilon){
            break;
        }

        
        // Newton iteration
        ConjugateGradientHessians(stepSettings);

        float maxStep =
            Paralell::MaxLength(
                DELTA_POSITION,
                PLACEHOLDER_FLOAT1,
                NumVertices(),
                dispatcher);

        //std::cout << "Newton step = " << maxStep << std::endl;

        Paralell::Copy(DELTA_POSITION, TRIAL_POSITIONS, NumVertices(), dispatcher);
        Paralell::Add(POSITION_ITERATE, TRIAL_POSITIONS, NumVertices(), dispatcher);

        
        // Gradient descent
        // Construct trial positions for ccd
        // Paralell::Multiply(GRADIENT, -alpha, NumVertices(), dispatcher);

        // Paralell::Copy(GRADIENT, TRIAL_POSITIONS, NumVertices(), dispatcher);
        // Paralell::Add(POSITION_ITERATE, TRIAL_POSITIONS, NumVertices(), dispatcher);

        // CCD
        float minTOI = safeStepSize(this, stepSettings);

        if(minTOI < 1.0f)
        {
            Paralell::Multiply(
                DELTA_POSITION,
                minTOI * 0.99f,
                NumVertices(),
                dispatcher);

            Paralell::Add(
                DELTA_POSITION,
                POSITION_ITERATE,
                NumVertices(),
                dispatcher);

            // break;
        }
        else
        {
            Paralell::Add(
                DELTA_POSITION,
                POSITION_ITERATE,
                NumVertices(),
                dispatcher);
        }



    }


    auto end = std::chrono::system_clock::now();

    std::chrono::duration<double> elapsed_seconds = end - start;

    // std::cout << elapsed_seconds.count() << std::endl;

    if(iterations >= maxIterations){
        std::cerr << "Failed to converge" << std::endl;
        return false;
    }

    //std::cout << "Iterations done: " << iterations << std::endl;


    return true;
}

void IpcSolver::ConjugateGradientHessians(
    SimulationSettings& settings)
{
    const int n = NumVertices();

    // r = -gradient
    Paralell::Copy(
        GRADIENT,
        CG_RESIDUAL,
        n,
        dispatcher);

    Paralell::Multiply(
        CG_RESIDUAL,
        -1.0f,
        n,
        dispatcher);

    // p = r
    Paralell::Copy(
        CG_RESIDUAL,
        CG_DIRECTION,
        n,
        dispatcher);

    // x = 0
    Paralell::SetValue(
        DELTA_POSITION,
        float3::Zero,
        n,
        dispatcher);

    float rho = Paralell::Dot(
        CG_RESIDUAL,
        CG_RESIDUAL,
        PLACEHOLDER_FLOAT1,
        n,
        dispatcher);

    float rho0 = rho;
    if (rho0 <= 0.0f)
        return;

    const int maxCGIterations = 50;

    for(int iteration = 0;
        iteration < maxCGIterations;
        ++iteration)
    {
        // ----------------------------------------------------
        // AP = H * P
        // ----------------------------------------------------

        

        ApplyHessian(
            settings,
            CG_DIRECTION,
            CG_HESSIAN_AP);

        // ----------------------------------------------------
        // alpha = rho / (p dot Ap)
        // ----------------------------------------------------

        float pAp = Paralell::Dot(
            CG_DIRECTION,
            CG_HESSIAN_AP,
            PLACEHOLDER_FLOAT1,
            n,
            dispatcher);

        if(pAp <= 0.0f)
        {
            // Hessian isn't positive definite.
            // More on this below.
            std::cout << "Hessian isn't positive definite" << std::endl;
            break;
        }

        float alpha = rho / pAp;

        /*std::cout
            << "CG " << iteration
            << " rho=" << sqrt(rho)
            << " pAp=" << pAp
            << " alpha=" << alpha
            << std::endl;*/

        // ----------------------------------------------------
        // x = x + alpha p
        // ----------------------------------------------------

        Paralell::Copy(CG_DIRECTION, PLACEHOLDER_FLOAT3, NumVertices(), dispatcher);
        Paralell::Multiply(PLACEHOLDER_FLOAT3, alpha, NumVertices(), dispatcher);
        Paralell::Add(PLACEHOLDER_FLOAT3, DELTA_POSITION, NumVertices(), dispatcher);
        

        // ----------------------------------------------------
        // r = r - alpha Ap
        // ----------------------------------------------------

        Paralell::Copy(CG_HESSIAN_AP, PLACEHOLDER_FLOAT3, NumVertices(), dispatcher);
        Paralell::Multiply(PLACEHOLDER_FLOAT3, alpha, NumVertices(), dispatcher);
        Paralell::Subtract(PLACEHOLDER_FLOAT3, CG_RESIDUAL, NumVertices(), dispatcher);

        // ----------------------------------------------------
        // rho_new
        // ----------------------------------------------------

        float rhoNew = Paralell::Dot(
            CG_RESIDUAL,
            CG_RESIDUAL,
            PLACEHOLDER_FLOAT1,
            n,
            dispatcher);

        /*std::cout
            << "CG " << iteration
            << " |r|=" << sqrt(rhoNew)
            << " rel=" << sqrt(rhoNew / rho0)
            << std::endl;
        */

        // relative convergence
        if(sqrt(rhoNew) < 1e-4f * sqrt(rho0)){
            //std::cout << "CG: " << iteration << std::endl;
            break;
        }

        float beta = rhoNew / rho;

        // ----------------------------------------------------
        // p = r + beta p
        // ----------------------------------------------------

        Paralell::Multiply(
            CG_DIRECTION,
            beta,
            n,
            dispatcher);

        Paralell::Add(
            CG_RESIDUAL,
            CG_DIRECTION,
            n,
            dispatcher);

        

        rho = rhoNew;
    }
}

void IpcSolver::ApplyHessian(
    SimulationSettings& settings,
    std::string direction,
    std::string result)
{
    int n = NumVertices();

    Paralell::SetValue(
            CG_HESSIAN_AP,
            float3::Zero,
            n,
            dispatcher);

    // -----------------------------------------------
    // Inertia + barrier
    // -----------------------------------------------

    DispatchConfig vertexConfig(n);

    vertexConfig.Buffer(POSITION_ITERATE);
    vertexConfig.Buffer(MASSES);
    vertexConfig.Buffer(CLOSEST_DISTANCE);
    vertexConfig.Buffer(CLOSEST_POINTS);

    vertexConfig.Buffer(direction);
    vertexConfig.Buffer(result);

    vertexConfig.Uniform("maxElements", n);
    /*vertexConfig.Uniform(
        "deltaTime",
        settings.deltaTime);*/

    vertexConfig.Uniform(
        "dHat",
        0.1f);

    dispatcher->Dispatch(
        "vertex_hessian.comp",
        vertexConfig);


    // -----------------------------------------------
    // Springs
    // -----------------------------------------------

    DispatchConfig springConfig(NumDistances());

    springConfig.Buffer(POSITION_ITERATE);
    springConfig.Buffer(direction);
    springConfig.Buffer(result);
    springConfig.Buffer(DISTANCE);

    springConfig.Uniform("deltaTime", settings.deltaTime);

    springConfig.Uniform(
        "maxElements",
        NumDistances());

    springConfig.Uniform(
        "springStiffness",
        10000.0f);

    dispatcher->Dispatch(
        "spring_hessian.comp",
        springConfig);
}



void IpcSolver::enusreBufferSize(){
    int numVertices = NumVertices();
    int oldElements = bufferManager->NumElements(POSITION_ITERATE);

    if(numVertices > oldElements){
        bufferManager->AppendData(POSITION_ITERATE, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(GRADIENT, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(INERTA_PREDICTION, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(MASSES, std::vector<float>(numVertices - oldElements));
        bufferManager->AppendData(PLACEHOLDER_FLOAT1, std::vector<float>(numVertices - oldElements));
        bufferManager->AppendData(PLACEHOLDER_FLOAT3, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(TOIs, std::vector<float>(numVertices - oldElements));
        bufferManager->AppendData(TRIAL_POSITIONS, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(CLOSEST_POINTS, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(DELTA_POSITION, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(CG_RESIDUAL, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(CG_DIRECTION, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(CG_HESSIAN_AP, std::vector<float3>(numVertices - oldElements));
        bufferManager->AppendData(CLOSEST_DISTANCE, std::vector<float>(numVertices - oldElements));
    }

}

