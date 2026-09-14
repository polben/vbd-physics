#include "gipc.h"
#include "bvh_builder.h"
#include "color_utils.h"
#include "compute_dispatcher.h"
#include "contact_utilities.h"
#include "hessian_builder.h"
#include "potential_evaluator.h"
#include "toi_calculator.h"
#include "dispatch_config.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "simulation_settings.h"
#include "solver_base.h"
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>
#include "compute_utilities.h"

GIPC::GIPC(OpenglContext* solverContext) : SolverBase(solverContext){

    this->dispatcher = std::make_unique<ComputeDispatcher>(solverContext, bufferManager.get());
    this->bvhBuilder = std::make_unique<BvhBuilder>(dispatcher.get());
    this->toiCalculator = std::make_unique<ToiCalculator>(dispatcher.get(), bvhBuilder.get());
    this->contactUtility = std::make_unique<ContactUtility>(dispatcher.get(), bvhBuilder.get());
    this->potentialEvaluator = std::make_unique<PotentialEvaluator>(dispatcher.get(), bvhBuilder.get(), barrierEpsilon);
    this->hessianBuilder = std::make_unique<HessianBuilder>(dispatcher.get(), bvhBuilder.get());
    
    // todo: use ensure buffer
    bufferManager->addBuffer(GRADIENT);
    bufferManager->addBuffer(X);

    bufferManager->addBuffer(R);
    bufferManager->addBuffer(P);
    bufferManager->addBuffer(DX);
    bufferManager->addBuffer(AP);

    bufferManager->addBuffer(MASS);

    bufferManager->addBuffer(MIN_FEASABLE_STEP_SIZE);

    bufferManager->addBuffer(LOCK_BUFFER);



}

bool failedToConverge = false;
int maxNewtons = 0;
int maxConjugates = 0;


void GIPC::Integrate(SimulationSettings& stepSettings, GraphicsData* debugData){

    if(failedToConverge){
        return;
    }

    std::vector<edge> edges;
    bufferManager->getData(EDGES, edges);

    int numPositions = bufferManager->NumElements(POSITION);
    for(const edge& e : edges){
        if(e.a < 0 || e.a >= numPositions || e.b < 0 || e.b >= numPositions){
            std::cerr << "Edge indices dont match\n";
            return;
        }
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

    

    int MaxNewtonIterations = 300;
    int iteration = 0;
    double convergenceEpsilon = 0.0001;
    int totalCgIterations = 0;
    
    

    daabb sceneDab = bvhBuilder->BuildEdgeBvh(
        X,
        EDGES,
        barrierEpsilon
    );

    float3 sceneMin;
    sceneMin.x = sceneDab.min.x;
    sceneMin.y = sceneDab.min.y;
    sceneMin.z = sceneDab.min.z;
    float3 sceneMax;
    sceneMax.x = sceneDab.max.x;
    sceneMax.y = sceneDab.max.y;
    sceneMax.z = sceneDab.max.z;

    const double bboxDiagonal =
        static_cast<double>(
            float3::length(sceneMax - sceneMin));

    contactUtility->InitializeAdaptiveK(
        bboxDiagonal,
        barrierEpsilon);

    

    while(iteration < MaxNewtonIterations){

        daabb sceneDab = bvhBuilder->BuildEdgeBvh(
            X, 
            EDGES, 
            barrierEpsilon
        );

        
        initialGradient(stepSettings); // g = 0 + inerta, gravity
        springGradient(stepSettings); // g += Gspring...

        std::string BARRIER_GRADIENT = "barrierGradientIPCtmp";
        ComputeUtilities::ensureBuffer<double3>(BARRIER_GRADIENT, NumVertices(), bufferManager.get());
        ComputeUtilities::ZeroD3(dispatcher.get(), BARRIER_GRADIENT);

        contactUtility->BoundaryGradient(stepSettings, X, BARRIER_GRADIENT, /*barrierStiffness*/1.0, barrierEpsilon);
        contactUtility->EdgeBarrierGradient(stepSettings, X, EDGES, BARRIER_GRADIENT, debugData,  /*barrierStiffness*/1.0, barrierEpsilon);

        double barrierGradientNorm = ComputeUtilities::Double3Dot(
            dispatcher.get(), NumVertices(), BARRIER_GRADIENT, BARRIER_GRADIENT);


        // todo: this needs some revision
        double k = 1000000.0; /*contactUtility->AdaptiveK(
            GRADIENT,
            BARRIER_GRADIENT
        );*/

        ComputeUtilities::AddD3(dispatcher.get(), 
            BARRIER_GRADIENT,
            GRADIENT,
            k
        );

        // std::cout << "k: " << k << std::endl;
        /*std::cout << "min scene D: " << contactUtility->MinSceneDistance(
            stepSettings, 
            POSITION,
            EDGES,
            dispatcher.get()
        ) << std::endl;*/

        bool validNewton = newtonStep(stepSettings, &totalCgIterations, k);
        if(!validNewton){
            std::cout << "invalid newton step" << std::endl;
            failedToConverge = true;
            break;
        }

        //std::cout << "Total hessian entries=" << hessianBuilder->totalIHessians << std::endl;

        
        if(checkConvergence(stepSettings, convergenceEpsilon)){
            break;
        }

        iteration++;
        
        double minAlpha = 1e-5;

        double alpha = 1.0;
        alpha = std::min(alpha, toiCalculator->MinBoundaryTOI(
            X, DX, stepSettings.bounds.min, stepSettings.bounds.max));
        alpha = std::min(alpha, toiCalculator->MinEdgeTOI(
            X, DX, EDGES, barrierEpsilon));
        alpha *= 0.99;

        double Abest = alpha; //todo: line search ignores edge barrier energy
        double Ebest = potentialEvaluator->TotalPotentialEnergy(
            "icpPotentialEnergy",
            stepSettings,
            gravity,
            springStiffness,
            k,
            barrierEpsilon,
            X0,
            X,
            VELOCITY,
            MASS,
            DISTANCE,
            EDGES
        );
        double Estart = Ebest;
        
        int lineIterDone = 0;
        while(alpha >= minAlpha){
            //skip line search
            //break;

            DispatchConfig stepFeasibleConfig(NumVertices());
            stepFeasibleConfig.Buffer(X);
            stepFeasibleConfig.Buffer(DX);
            stepFeasibleConfig.Buffer(X_FEASIBLE);
            stepFeasibleConfig.Uniform("numVertices", NumVertices());
            stepFeasibleConfig.Uniform("feasableStep", alpha);
            dispatcher->Dispatch("step_feasible.comp", stepFeasibleConfig);


            double Etrial = potentialEvaluator->TotalPotentialEnergy(
                "icpPotentialEnergy",
                stepSettings,
                gravity,
                springStiffness,
                k, // todo: same k?
                barrierEpsilon,
                X0,
                X_FEASIBLE,
                VELOCITY,
                MASS,
                DISTANCE,
                EDGES
            );

            if(Etrial < Ebest){
                Abest = alpha;
                Ebest = Etrial;
                break;
            }

            alpha /= 2.0;
            lineIterDone++;

        }

        if(Ebest == Estart){
            //std::cout << "Line search did not decrease energy\n";
        }else if(Ebest < Estart && lineIterDone > 0){
            //std::cout << "Line search worked! ITERS="<< lineIterDone << "\n";
        }else if(Ebest > Estart){
            std::cout << "HUH?="<< lineIterDone << "\n";
            failedToConverge = true;
            break;
        }

        if(Ebest > Estart){
            std::cout << "Error? E not decreasing between newton steps!" << std::endl;
            //failedToConverge = true;
            //break;
        }

        DispatchConfig stepFeasibleConfig(NumVertices());
        stepFeasibleConfig.Buffer(X);
        stepFeasibleConfig.Buffer(DX);
        stepFeasibleConfig.Buffer(X_FEASIBLE);

        stepFeasibleConfig.Uniform("numVertices", NumVertices());
        stepFeasibleConfig.Uniform("feasableStep", Abest);

        dispatcher->Dispatch("step_feasible.comp", stepFeasibleConfig);

        DispatchConfig updateXConfig(NumVertices());
        updateXConfig.Buffer(X_FEASIBLE);
        updateXConfig.Buffer(X);
        updateXConfig.Uniform("numVertices", (unsigned int)NumVertices());
        dispatcher->Dispatch("finish_newton.comp", updateXConfig);

    }



    if(iteration > maxNewtons){
        maxNewtons = iteration;
        std::cout << "max_newtons=" << maxNewtons << std::endl;
    }

    if(iteration >= MaxNewtonIterations){
        failedToConverge = true;
    }

    if(failedToConverge){
        std::cerr << "Failed to converge" << std::endl;
        return;
    }

    DispatchConfig finishConfig(NumVertices());
    finishConfig.Buffer(X0);
    finishConfig.Buffer(VELOCITY);
    finishConfig.Buffer(X);

    finishConfig.Uniform("numVertices", NumVertices());
    finishConfig.Uniform("dt", stepSettings.deltaTime);

    dispatcher->Dispatch("finish_gicp.comp", finishConfig);

    // info
    {
        CheckGlError("Integrate had GL error");


        auto end = std::chrono::system_clock::now();
        std::chrono::duration<double> elapsedSec = end - start;

        //std::cout << "GIPC: [timestep=" << timestep << ", elapsed=" << elapsedSec.count() << "s, newton=" << iteration << ", totalCg=" << totalCgIterations << "]" << std::endl;

        bool printIterations = false;
        if(printIterations){
            std::cout << "newton_its=" << iteration << std::endl;
        }

        bool printDispatchInfo = false;
        if(printDispatchInfo){
            printDispatchInformation();
        }
    }
}

bool GIPC::checkConvergence(SimulationSettings& stepSetting, double epsilon){
    double pMax = std::sqrt(ComputeUtilities::Double3MaxLengthSquared(dispatcher.get(), NumVertices(), 
        DX));
    if(pMax * (1.0 / stepSetting.deltaTime) < epsilon){
        return true;
    }

    return false;
}


double GIPC::feasibleStepSize(SimulationSettings& stepSettings){
    double feasableStep = 1.0;

    daabb boundary;
    boundary.min = double3(stepSettings.bounds.min);
    boundary.max = double3(stepSettings.bounds.max);

    
    
    return feasableStep;
}

double maxAxis = 0.0;



bool GIPC::newtonStep(SimulationSettings& stepSettings, int* totalCgIterations, double kappa){

    DispatchConfig initCG(NumVertices());
    initCG.Buffer(R);
    initCG.Buffer(P);
    initCG.Buffer(AP);
    initCG.Buffer(GRADIENT);
    initCG.Buffer(DX); // = 0
    initCG.Buffer(MASS);

    initCG.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("init_cg.comp", initCG);


    double rho = ComputeUtilities::Double3Dot(
        dispatcher.get(), NumVertices(), R, R);

    double rho0 = rho;

    if (rho0 <= 0.0){
        std::cout << "cg immediately converged" << std::endl;
        return true;
    }

    int maxConjugateGradientiterations = 300;
    int i = 0;

    bool brokenConfig = false;
    

    hessianBuilder->BuildHessians(
        X,
        X0,
        MASS,
        DISTANCE,
        EDGES,
        springStiffness,
        barrierEpsilon,
        kappa,
        stepSettings.deltaTime,
        stepSettings
    );

    while(i < maxConjugateGradientiterations){
        i++;

        hessianBuilder->HVP(
            P,
            AP,
            DISTANCE
        );


        double pAp = ComputeUtilities::Double3Dot(
            dispatcher.get(), NumVertices(), P, AP);

        /*
            If we encounter an non-spd, we break from cg, and use the current best minimizing dx
            If we iterate trough the full conjugate from the fist nonspd hessian
        */
        if(pAp <= 0.0 && i == 0)
        {
            std::cout << i << " Hessian isn't positive definite on the first iteration!!!" << std::endl;
            brokenConfig = true;
            break;
        }

        if(pAp <= 0.0){
            std::cout << "encountered a non spd it=" << i << std::endl;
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

        double rhoNew = ComputeUtilities::Double3Dot(
            dispatcher.get(), NumVertices(), R, R);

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

    if(brokenConfig){
        std::vector<double3> dxes;
        bufferManager->getData(DX, dxes);
        for(int i = 0 ; i < NumVertices(); i++){
            std::cout << dxes[i].y << " ";
        }
        std::cout << std::endl;     
    }


    if(i > maxConjugates){
        maxConjugates = i;
        std::cout << "max_cg=" << maxConjugates << std::endl;
    }

    *totalCgIterations += i;

    if(i >= maxConjugateGradientiterations){
        std::cerr << "Conjugate gradient not fully converged" << std::endl;
    }

    return true;
}

/// Gradients

void GIPC::initialGradient(SimulationSettings& stepSettings){
    DispatchConfig initalConfig(NumVertices());
    initalConfig.Buffer(X0);
    initalConfig.Buffer(V0);
    initalConfig.Buffer(X);
    initalConfig.Buffer(MASS);
    initalConfig.Buffer(GRADIENT);

    initalConfig.Uniform(NUM_VERTICES, NumVertices());
    initalConfig.Uniform("gravity", gravity);
    initalConfig.Uniform("dt", stepSettings.deltaTime);

    dispatcher->Dispatch("initial_gradient.comp", initalConfig);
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
    springGradientConfig.Buffer(MASS);
    springGradientConfig.Buffer(LOCK_BUFFER);
    springGradientConfig.Buffer(GRADIENT);
    springGradientConfig.Buffer(DISTANCE);

    springGradientConfig.Uniform("numDistances", NumDistances());
    springGradientConfig.Uniform("springStiffness", springStiffness);
    springGradientConfig.Uniform("dt", stepSettings.deltaTime);


    dispatcher->Dispatch("spring_gradient.comp", springGradientConfig);
}

/// Hessians

void GIPC::initialAP(SimulationSettings& settings){
    DispatchConfig inertraHessianConfig(NumVertices());
    inertraHessianConfig.Buffer(MASS);
    inertraHessianConfig.Buffer(P);
    inertraHessianConfig.Buffer(AP);

    inertraHessianConfig.Uniform(NUM_VERTICES, NumVertices());

    dispatcher->Dispatch("initial_ap.comp", inertraHessianConfig);
}

void GIPC::springAP(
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
    springHessianConfig.Buffer(MASS);



    springHessianConfig.Uniform("numDistances",NumDistances());
    springHessianConfig.Uniform("springStiffness",springStiffness);
    springHessianConfig.Uniform("dt",settings.deltaTime);


    dispatcher->Dispatch("spring_hessians.comp", springHessianConfig);
}


/// Buffers and utils

void GIPC::matchNewestSizes(){
    int numPositions = NumVertices();
    int numGradients = bufferManager->NumElements(GRADIENT);

    ComputeUtilities::ensureBuffer<double3>(X_FEASIBLE, numPositions, bufferManager.get());

    if(numPositions > numGradients){
        bufferManager->AppendData(GRADIENT, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(X, std::vector<double3>(numPositions - numGradients));

        bufferManager->AppendData(R, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(P, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(AP, std::vector<double3>(numPositions - numGradients));
        bufferManager->AppendData(DX, std::vector<double3>(numPositions - numGradients));

        bufferManager->AppendData(MASS, std::vector<double>(numPositions - numGradients));
        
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

void GIPC::printDispatchInformation(){
    const auto& dispatchInfoMap = dispatcher->GetDispatchInfoMap();

    std::vector<std::pair<std::string, const DispatchInfo*>> sorted;
    sorted.reserve(dispatchInfoMap.size());

    for (const auto& [name, dispatchInfo] : dispatchInfoMap) {
        sorted.emplace_back(name, &dispatchInfo);
    }

    std::sort(sorted.begin(), sorted.end(),
        [](const auto& a, const auto& b) {
            return a.second->totalExecutionTime > b.second->totalExecutionTime;
        });

    for (const auto& [name, dispatchInfo] : sorted) {
        std::cout
            << "name=" << name
            << ", dispatched=" << dispatchInfo->numInvocations
            << ", avgTime=" << dispatchInfo->avgExecutionTime
            << ", total=" << dispatchInfo->totalExecutionTime
            << std::endl;
    }

    std::cout << std::endl;
}
