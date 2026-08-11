#include "ipc_solver.h"
#include "activate_context.h"
#include "color_utils.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"
#include "graphics_data.h"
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
    simContainer->GetBufferManager()->addBuffer(PLACEHOLDER_FLOAT1);
    simContainer->GetBufferManager()->addBuffer(PLACEHOLDER_FLOAT3);
    simContainer->GetBufferManager()->addBuffer(DISTANCES);
    simContainer->GetBufferManager()->addBuffer(CLOSEST_POINTS);
    simContainer->GetBufferManager()->addBuffer(TRIAL_POSITIONS);
    simContainer->GetBufferManager()->addBuffer(TOIs);
    simContainer->GetBufferManager()->addBuffer(DELTA_POSITION);
    simContainer->GetBufferManager()->addBuffer(CG_RESIDUAL);
    simContainer->GetBufferManager()->addBuffer(CG_DIRECTION);
    simContainer->GetBufferManager()->addBuffer(CG_HESSIAN_AP);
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

    void addGravityInertaGradient(IpcSolver* solver, SimulationSettings& stepSettings){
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

        float boundaryTOI = Paralell::Min(solver->TOIs, solver->PLACEHOLDER_FLOAT1, solver->NumElements(), solver->dispatcher);
    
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
        
        Paralell::SetValue(GRADIENT, float3::Zero, NumElements(), dispatcher);

        addGravityInertaGradient(this, stepSettings);
        addSpringGradient(this, stepSettings);

        closestPointVertex(this, stepSettings);

        addBarrierGradient(this, stepSettings, barrierThickness);

        // gradient calculated
        float maxGradient = Paralell::MaxLength(GRADIENT, PLACEHOLDER_FLOAT1, NumElements(), dispatcher);
        if(maxGradient < convergenceEpsilon){
            break;
        }

        
        // Newton iteration
        ConjugateGradientHessians(stepSettings);

        float maxStep =
            Paralell::MaxLength(
                DELTA_POSITION,
                PLACEHOLDER_FLOAT1,
                NumElements(),
                dispatcher);

        //std::cout << "Newton step = " << maxStep << std::endl;

        Paralell::Copy(DELTA_POSITION, TRIAL_POSITIONS, NumElements(), dispatcher);
        Paralell::Add(POSITION_ITERATE, TRIAL_POSITIONS, NumElements(), dispatcher);

        
        // Gradient descent
        // Construct trial positions for ccd
        // Paralell::Multiply(GRADIENT, -alpha, NumElements(), dispatcher);

        // Paralell::Copy(GRADIENT, TRIAL_POSITIONS, NumElements(), dispatcher);
        // Paralell::Add(POSITION_ITERATE, TRIAL_POSITIONS, NumElements(), dispatcher);

        // CCD
        float minTOI = safeStepSize(this, stepSettings);

        if(minTOI < 1.0f)
        {
            Paralell::Multiply(
                DELTA_POSITION,
                minTOI * 0.99f,
                NumElements(),
                dispatcher);

            Paralell::Add(
                DELTA_POSITION,
                POSITION_ITERATE,
                NumElements(),
                dispatcher);

            // break;
        }
        else
        {
            Paralell::Add(
                DELTA_POSITION,
                POSITION_ITERATE,
                NumElements(),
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

    std::cout << "Iterations done: " << iterations << std::endl;


    return true;
}

void IpcSolver::ConjugateGradientHessians(
    SimulationSettings& settings)
{
    const int n = NumElements();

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

        Paralell::Copy(CG_DIRECTION, PLACEHOLDER_FLOAT3, NumElements(), dispatcher);
        Paralell::Multiply(PLACEHOLDER_FLOAT3, alpha, NumElements(), dispatcher);
        Paralell::Add(PLACEHOLDER_FLOAT3, DELTA_POSITION, NumElements(), dispatcher);
        

        // ----------------------------------------------------
        // r = r - alpha Ap
        // ----------------------------------------------------

        Paralell::Copy(CG_HESSIAN_AP, PLACEHOLDER_FLOAT3, NumElements(), dispatcher);
        Paralell::Multiply(PLACEHOLDER_FLOAT3, alpha, NumElements(), dispatcher);
        Paralell::Subtract(PLACEHOLDER_FLOAT3, CG_RESIDUAL, NumElements(), dispatcher);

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
            std::cout << "CG: " << iteration << std::endl;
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
    int n = NumElements();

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
    vertexConfig.Buffer(DISTANCES);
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

    DispatchConfig springConfig(NumEdges());

    springConfig.Buffer(POSITION_ITERATE);
    springConfig.Buffer(direction);
    springConfig.Buffer(result);
    springConfig.Buffer(EDGES);

    springConfig.Uniform("deltaTime", settings.deltaTime);

    springConfig.Uniform(
        "maxElements",
        NumEdges());

    springConfig.Uniform(
        "springStiffness",
        10000.0f);

    dispatcher->Dispatch(
        "spring_hessian.comp",
        springConfig);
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
        simContainer->GetBufferManager()->AppendData(PLACEHOLDER_FLOAT1, std::vector<float>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(PLACEHOLDER_FLOAT3, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(DISTANCES, std::vector<float>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(TOIs, std::vector<float>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(TRIAL_POSITIONS, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(CLOSEST_POINTS, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(DELTA_POSITION, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(CG_RESIDUAL, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(CG_DIRECTION, std::vector<float3>(numElements - oldElements));
        simContainer->GetBufferManager()->AppendData(CG_HESSIAN_AP, std::vector<float3>(numElements - oldElements));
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