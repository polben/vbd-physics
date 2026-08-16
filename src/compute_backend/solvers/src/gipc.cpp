#include "gipc.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"
#include "parallel_math.h"
#include "scalars_math.h"
#include "simulation_settings.h"
#include "solver_base.h"
#include <iostream>
#include <memory>
#include <string>
#include <vector>


GIPC::GIPC(OpenglContext* solverContext) : SolverBase(solverContext){

    this->dispatcher = std::make_unique<ComputeDispatcher>(solverContext, bufferManager.get());

    bufferManager->addBuffer(GRADIENT);
    bufferManager->addBuffer(X);
    bufferManager->addBuffer(SUM_DX);

    bufferManager->addBuffer(R);
    bufferManager->addBuffer(P);
    bufferManager->addBuffer(DX);
    bufferManager->addBuffer(AP);

    bufferManager->addBuffer(MASS);
    bufferManager->addBuffer(DOUBLE1_BUFFER);

    bufferManager->addBuffer(MIN_FEASABLE_STEP_SIZE);

    bufferManager->addBuffer(LOCK_BUFFER);


}

bool failedToConverge = false;

void GIPC::Integrate(SimulationSettings& stepSettings){

    if(failedToConverge){
        return;
    }

    timestep++;

    auto start = std::chrono::system_clock::now();

    matchNewestSizes();

    DispatchConfig initConfig(NumVertices());
    initConfig.Buffer(POSITION);
    initConfig.Buffer(INFO);

    initConfig.Buffer(MASS); // = info.mass
    initConfig.Buffer(X); // = positions
    initConfig.Buffer(DX); // = 0


    initConfig.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("init_gipc.comp", initConfig);

    int maxIterations = 100;
    int i = 0;
    double convergenceEpsilon = 0.001;


    int totalCgIterations = 0;

    Parallel::SetValue(SUM_DX, double3(), NumVertices(), dispatcher);

    while(i < maxIterations){
        i++;
        if(i >= maxIterations){
            failedToConverge = true;
            break;
        }

        Parallel::SetValue(GRADIENT, double3(), NumVertices(), dispatcher);
        
        inertalGradient(stepSettings);

        gravityGradient(stepSettings);

        springGradient(stepSettings);

        wallBarrierGradient(stepSettings);
        
        //vertexTriangleBarrierGradient(stepSettings);

        // gradient calculated
        double maxGradient = Parallel::MaxLength(GRADIENT, DOUBLE1_BUFFER, NumVertices(), dispatcher);
        double sumGradient = Parallel::SumLength(GRADIENT, DOUBLE1_BUFFER, NumVertices(), dispatcher);
        
        if(maxGradient <= convergenceEpsilon){
            break;
        }
        
        newtonStep(stepSettings, &totalCgIterations);

        // [0, 1]
        bool toiSuccess = false;
        double feasableStepSize = 0.0;
        calculateMinTOI(stepSettings, &toiSuccess, &feasableStepSize);
        
        if(!toiSuccess){
            std::cerr << "TOI calculation failed" << std::endl;
            failedToConverge = true;
            break;
        }

        DispatchConfig finishNewtonConfig(NumVertices());
        finishNewtonConfig.Buffer(X0);
        finishNewtonConfig.Buffer(SUM_DX);
        finishNewtonConfig.Buffer(DX);
        finishNewtonConfig.Buffer(X);

        finishNewtonConfig.Uniform(NUM_VERTICES, NumVertices());
        finishNewtonConfig.Uniform("feasableStep", feasableStepSize * 0.99);

        dispatcher->Dispatch("finish_newton.comp", finishNewtonConfig);

    }


    if(failedToConverge){
        std::cerr << "Failed to converge" << std::endl;
        return;
    }

    DispatchConfig finishConfig(NumVertices());
    finishConfig.Buffer(X0);
    finishConfig.Buffer(VELOCITY);
    finishConfig.Buffer(X);
    finishConfig.Buffer(INFO);

    finishConfig.Uniform(NUM_VERTICES, NumVertices());
    finishConfig.Uniform("dt", stepSettings.deltaTime);

    dispatcher->Dispatch("finish_gicp.comp", finishConfig);


    CheckGlError("Integrate had GL error");


    auto end = std::chrono::system_clock::now();
    std::chrono::duration<double> elapsedSec = end - start;

    std::cout << "GIPC: [timestep=" << timestep << ", elapsed=" << elapsedSec.count() << "s, newton=" << i << ", totalCg=" << totalCgIterations << "]" << std::endl;

    
}

void GIPC::newtonStep(SimulationSettings& stepSettings, int* totalCgIterations){

    DispatchConfig initCG(NumVertices());
    initCG.Buffer(R);
    initCG.Buffer(P);
    initCG.Buffer(AP);
    initCG.Buffer(GRADIENT);
    initCG.Buffer(DX); // = 0

    initCG.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("init_cg.comp", initCG);


    double rho = Parallel::Dot(R, R, DOUBLE1_BUFFER, NumVertices(), dispatcher);
    double rho0 = rho;

    if (rho0 <= 0.0){
        std::cout << "cg immediately converged" << std::endl;
        return;
    }

    int maxConjugateGradientiterations = 200;
    int i = 0;


    while(i < maxConjugateGradientiterations){
        i++;

        Parallel::SetValue(AP, double3(), NumVertices(), dispatcher);
        

        inertaHessians(stepSettings);

        gravityHessians(); // void, constant
        
        springHessians(stepSettings);

        wallBarrierHessians(stepSettings);

        //vertexTriangleBarrierHessian(stepSettings);

        double pAp = Parallel::Dot(P, AP, DOUBLE1_BUFFER, NumVertices(), dispatcher);
        if(pAp <= 0.0)
        {
            // Hessian isn't positive definite.
            std::cout << "Hessian isn't positive definite" << std::endl;
            break;
        }

        double alpha = rho / pAp;

        DispatchConfig alphaUpdateConfig(NumVertices());
        alphaUpdateConfig.Buffer(DX);
        alphaUpdateConfig.Buffer(R);
        alphaUpdateConfig.Buffer(P);
        alphaUpdateConfig.Buffer(AP);

        alphaUpdateConfig.Uniform(NUM_VERTICES, NumVertices());
        alphaUpdateConfig.Uniform("alpha", alpha);

        dispatcher->Dispatch("cg_alpha_update.comp", alphaUpdateConfig);

        double rhoNew = Parallel::Dot(R, R, DOUBLE1_BUFFER, NumVertices(), dispatcher);
        // relative convergence
        if(sqrt(rhoNew) < 0.001 * sqrt(rho0)){
            //std::cout << "cg converged" << std::endl;
            break;
        }

        double beta = rhoNew / rho;

        DispatchConfig betaUpdateConfig(NumVertices());
        betaUpdateConfig.Buffer(P);
        betaUpdateConfig.Buffer(R);

        betaUpdateConfig.Uniform("beta", beta);
        betaUpdateConfig.Uniform(NUM_VERTICES, NumVertices());

        dispatcher->Dispatch("cg_beta_update.comp", betaUpdateConfig);

        rho = rhoNew;




    }

    *totalCgIterations += i;

    if(i >= maxConjugateGradientiterations){
        std::cerr << "Conjugate gradient not fully converged" << std::endl;
    }
}

void GIPC::calculateMinTOI(SimulationSettings& stepSettings, bool* success, double* feasableStepSize){
    // calculate intersection between:
    //      x and x + dx


    ////////////// Reset vertex accd, toi = 1
    DispatchConfig accdResetConfig(NumVertices());
    accdResetConfig.Buffer(MIN_FEASABLE_STEP_SIZE);
    accdResetConfig.Uniform(NUM_VERTICES, NumVertices());
    dispatcher->Dispatch("accd_reset.comp", accdResetConfig);

    
    /////////////// TOIs, marching toward (1-fraction)*distance
    /////////////// Wall TOI
    DispatchConfig wallToiConfig(NumVertices());
    wallToiConfig.Buffer(X);
    wallToiConfig.Buffer(DX);
    wallToiConfig.Buffer(MIN_FEASABLE_STEP_SIZE);

    wallToiConfig.Uniform("numVertices", NumVertices());
    wallToiConfig.Uniform("minBounds", double3(stepSettings.bounds.min));
    wallToiConfig.Uniform("maxBounds", double3(stepSettings.bounds.max));
    wallToiConfig.Uniform("accdVertexScale", accdVertexScale);
    wallToiConfig.Uniform("safetyFactor", accdSafety);

    dispatcher->Dispatch("wall_toi.comp", wallToiConfig);

    // Triangle Vectex TOI
    /*DispatchConfig vertexTriangleToiConfig(NumVertices());
    vertexTriangleToiConfig.Buffer(X);
    vertexTriangleToiConfig.Buffer(DX);
    vertexTriangleToiConfig.Buffer(MIN_FEASABLE_STEP_SIZE);
    vertexTriangleToiConfig.Buffer(TRIANGLES);

    vertexTriangleToiConfig.Uniform("numVertices", NumVertices());
    vertexTriangleToiConfig.Uniform("numTriangles", NumTriangles());
    vertexTriangleToiConfig.Uniform("accdVertexScale", accdVertexScale);
    vertexTriangleToiConfig.Uniform("safetyFactor", accdSafety);

    dispatcher->Dispatch("vertex_triangle_toi.comp", vertexTriangleToiConfig);*/


    double minTOI = 1.0;

    std::vector<double> tois;
    bufferManager->getData(MIN_FEASABLE_STEP_SIZE, tois);

    for(int i = 0; i < tois.size(); i++){
        double t = tois[i];

        if(t < 0){
            std::cerr << "TOI: " << i << " is invalid" << std::endl;
            *success = false;
            *feasableStepSize = 0.0;
            return;
        }

        if(tois[i] < minTOI){
            minTOI = tois[i];
        }
    }

    *success = true;
    *feasableStepSize = minTOI;
}


/// Gradients

void GIPC::inertalGradient(SimulationSettings& stepSettings){
    DispatchConfig inertalConfig(NumVertices());
    inertalConfig.Buffer(SUM_DX);
    inertalConfig.Buffer(V0);
    inertalConfig.Buffer(INFO);
    inertalConfig.Buffer(GRADIENT);

    inertalConfig.Uniform(NUM_VERTICES, NumVertices());
    inertalConfig.Uniform("dt", stepSettings.deltaTime);


    dispatcher->Dispatch("inertal_gradient.comp", inertalConfig);
}

void GIPC::gravityGradient(SimulationSettings& stepSettings){
    DispatchConfig gravityConfig(NumVertices());
    gravityConfig.Buffer(GRADIENT);
    gravityConfig.Buffer(INFO);

    gravityConfig.Uniform(NUM_VERTICES, NumVertices());
    gravityConfig.Uniform("gravity", gravity);
    gravityConfig.Uniform("dt", stepSettings.deltaTime);

    dispatcher->Dispatch("gravity_gradient.comp", gravityConfig);

}

void GIPC::springGradient(
    SimulationSettings& stepSettings)
{
    DispatchConfig lockConfig(NumVertices());
    lockConfig.Buffer(LOCK_BUFFER);
    lockConfig.Uniform("numElements", NumVertices());
    dispatcher->Dispatch("lock_reset.comp", lockConfig);


    DispatchConfig springGradientConfig(
        NumDistances()
    );

    springGradientConfig.Buffer(X);
    springGradientConfig.Buffer(INFO);
    springGradientConfig.Buffer(LOCK_BUFFER);
    springGradientConfig.Buffer(GRADIENT);
    springGradientConfig.Buffer(DISTANCE);

    springGradientConfig.Uniform("numDistances", NumDistances());
    springGradientConfig.Uniform("springStiffness", springStiffness);
    springGradientConfig.Uniform("dt", stepSettings.deltaTime);


    dispatcher->Dispatch("spring_gradient.comp", springGradientConfig);
}

void GIPC::wallBarrierGradient(SimulationSettings& stepSettings){
    DispatchConfig wallBarrierConfig(NumVertices());
    wallBarrierConfig.Buffer(X);
    wallBarrierConfig.Buffer(GRADIENT);
    
    wallBarrierConfig.Uniform("numElements", NumVertices());
    wallBarrierConfig.Uniform("barrierEpsilon", barrierEpsilon);
    wallBarrierConfig.Uniform("wallMin", double3(stepSettings.bounds.min));
    wallBarrierConfig.Uniform("wallMax", double3(stepSettings.bounds.max));
    wallBarrierConfig.Uniform("dt", stepSettings.deltaTime);
    wallBarrierConfig.Uniform("barrierStiffness", barrierStiffness);

    dispatcher->Dispatch("wall_gradient.comp", wallBarrierConfig);

}

void GIPC::vertexTriangleBarrierGradient(SimulationSettings& stepSettings){
    DispatchConfig vertexTriangleGradientConfig(NumVertices());
    vertexTriangleGradientConfig.Buffer(X);
    vertexTriangleGradientConfig.Buffer(DX);
    vertexTriangleGradientConfig.Buffer(GRADIENT);
    vertexTriangleGradientConfig.Buffer(TRIANGLES);

    vertexTriangleGradientConfig.Uniform("numVertices", NumVertices());
    vertexTriangleGradientConfig.Uniform("numTriangles", NumTriangles());
    vertexTriangleGradientConfig.Uniform("barrierEpsilon", barrierEpsilon);
    vertexTriangleGradientConfig.Uniform("dt", stepSettings.deltaTime);
    vertexTriangleGradientConfig.Uniform("barrierStiffness", barrierStiffness);

    dispatcher->Dispatch("vertex_triangle_gradient.comp", vertexTriangleGradientConfig);

}

/// Hessians

void GIPC::inertaHessians(SimulationSettings& settings){
    DispatchConfig inertraHessianConfig(NumVertices());
    inertraHessianConfig.Buffer(MASS);
    inertraHessianConfig.Buffer(P);
    inertraHessianConfig.Buffer(AP);

    inertraHessianConfig.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("inerta_hessians.comp", inertraHessianConfig);
}

void GIPC::gravityHessians(){
    // gravity's first derivative is zero. gravityForce m*g = delta(x*m*g)
}

void GIPC::springHessians(
    SimulationSettings& settings)
{
    DispatchConfig lockConfig(NumVertices());
    lockConfig.Buffer(LOCK_BUFFER);
    lockConfig.Uniform("numElements", NumVertices());
    dispatcher->Dispatch("lock_reset.comp", lockConfig);


    DispatchConfig springHessianConfig(NumDistances());


    springHessianConfig.Buffer(X);
    springHessianConfig.Buffer(P);
    springHessianConfig.Buffer(LOCK_BUFFER);
    springHessianConfig.Buffer(AP);
    springHessianConfig.Buffer(DISTANCE);



    springHessianConfig.Uniform("numDistances",NumDistances());
    springHessianConfig.Uniform("springStiffness",springStiffness);
    springHessianConfig.Uniform("dt",settings.deltaTime);


    dispatcher->Dispatch("spring_hessians.comp", springHessianConfig);
}

void GIPC::wallBarrierHessians(SimulationSettings& stepSettings){
    DispatchConfig wallBarrierConfig(NumVertices());

    wallBarrierConfig.Buffer(X);
    wallBarrierConfig.Buffer(P);
    wallBarrierConfig.Buffer(AP);

    wallBarrierConfig.Uniform("numElements", NumVertices());
    wallBarrierConfig.Uniform("barrierEpsilon", barrierEpsilon);
    wallBarrierConfig.Uniform("wallMin",double3(stepSettings.bounds.min));
    wallBarrierConfig.Uniform("wallMax",double3(stepSettings.bounds.max));
    wallBarrierConfig.Uniform("dt", stepSettings.deltaTime);
    wallBarrierConfig.Uniform("barrierStiffness", barrierStiffness);

    dispatcher->Dispatch("wall_hessian.comp", wallBarrierConfig);
}

void GIPC::vertexTriangleBarrierHessian(SimulationSettings& stepSettings){
    DispatchConfig vertexTriangleHessianConfig(NumVertices());
    vertexTriangleHessianConfig.Buffer(X);
    vertexTriangleHessianConfig.Buffer(P);
    vertexTriangleHessianConfig.Buffer(AP);
    vertexTriangleHessianConfig.Buffer(TRIANGLES);
    
    vertexTriangleHessianConfig.Uniform("numVertices", NumVertices());
    vertexTriangleHessianConfig.Uniform("numTriangles", NumTriangles());
    vertexTriangleHessianConfig.Uniform("barrierEpsilon", barrierEpsilon);
    vertexTriangleHessianConfig.Uniform("dt", stepSettings.deltaTime);
    vertexTriangleHessianConfig.Uniform("barrierStiffness", barrierStiffness);

    dispatcher->Dispatch("vertex_triangle_hessian.comp", vertexTriangleHessianConfig);

}

/// Buffers and utils

void GIPC::matchNewestSizes(){
    int numPositions = NumVertices();
    int numGradients = bufferManager->NumElements(GRADIENT);

    if(numPositions > numGradients){
        bufferManager->AppendData(GRADIENT, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(X, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(SUM_DX, std::vector<double3>(numPositions - numGradients));

        bufferManager->AppendData(R, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(P, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(AP, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(DX, std::vector<double3>(numPositions - numGradients));

        bufferManager->AppendData(MASS, std::vector<double>(numPositions - numGradients));
        bufferManager->AppendData(DOUBLE1_BUFFER, std::vector<double>(numPositions - numGradients));
        
        bufferManager->AppendData(MIN_FEASABLE_STEP_SIZE, std::vector<double>(numPositions - numGradients));

        bufferManager->AppendData(LOCK_BUFFER, std::vector<unsigned int>(numPositions - numGradients));

    }
}

void GIPC::CheckGlError(const char* caller)
{
    GLenum err;
    while ((err = glGetError()) != GL_NO_ERROR)
    {
        std::cerr << "OpenGL error after "
                  << caller
                  << ": 0x"
                  << std::hex << err
                  << std::dec
                  << std::endl;
    }
}


void GIPC::applyParallelBuffer(const std::string& float3source, const std::string& double3destination){
    DispatchConfig applyParallelConfig(NumVertices());
    applyParallelConfig.Buffer(float3source);
    applyParallelConfig.Buffer(double3destination);
    applyParallelConfig.Uniform(NUM_VERTICES,NumVertices());
    dispatcher->Dispatch("apply_parallel.comp", applyParallelConfig);
}

void GIPC::resetParallelFloat3Buffer(const std::string& float3target){
    DispatchConfig resetFloat3(NumVertices());
    resetFloat3.Buffer(float3target);
    resetFloat3.Uniform(NUM_VERTICES, NumVertices());
    dispatcher->Dispatch("reset_parallel.comp", resetFloat3);
}

#include <iomanip>

void GIPC::printDouble3Buffer(std::string b, int numElements, int stride) {
    std::vector<double3> d;
    bufferManager->getData(b, d);

    std::cout << std::setprecision(15);
    std::cout << b << ": ";

    for (int i = 0; i < numElements; i += stride) {
        std::cout << "[" << d[i].x << ", "
                  << d[i].y << ", "
                  << d[i].z << "] ";
    }

    std::cout << "\n";
}

void GIPC::printFloat3Buffer(std::string b, int numElements, int stride) {
    std::vector<float3> d;
    bufferManager->getData(b, d);

    std::cout << b << ": ";

    for (int i = 0; i < numElements; i += stride) {
        std::cout << "[" << d[i].x << ", "
                  << d[i].y << ", "
                  << d[i].z << "] ";
    }

    std::cout << "\n";
}