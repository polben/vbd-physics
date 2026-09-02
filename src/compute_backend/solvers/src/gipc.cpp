#include "gipc.h"
#include "bvh_builder.h"
#include "color_utils.h"
#include "compute_dispatcher.h"
#include "contact_utilities.h"
#include "potential_evaluator.h"
#include "toi_calculator.h"
#include "dispatch_config.h"
#include "graphics_data.h"
#include "scalars_math.h"
#include "simulation_settings.h"
#include "solver_base.h"
#include <X11/Xutil.h>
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
    this->contactUtility = std::make_unique<ContactUtility>(dispatcher.get(), bvhBuilder.get(), barrierEpsilon);
    this->potentialEvaluator = std::make_unique<PotentialEvaluator>(dispatcher.get(), bvhBuilder.get(), barrierEpsilon);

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

bool GIPC::TestEnergy(SimulationSettings& stepSettings){
    double EcurrentTotal = potentialEvaluator->TotalPotentialEnergy(
        "icpPotentialEnergy",
        stepSettings,
        gravity,
        springStiffness,
        ContactUtility::barrierStiffness,
        barrierEpsilon,
        X0,
        X,
        VELOCITY,
        MASS,
        DISTANCE,
        EDGES
    );

    double Edebug = potentialEvaluator->PotentialGradient(
        GRADIENT,
        stepSettings, 
        gravity, 
        springStiffness, 
        ContactUtility::barrierStiffness, 
        barrierEpsilon, 
        X0, 
        X, 
        V0, 
        MASS, 
        DISTANCE, 
        EDGES
    );

    if(EcurrentTotal != Edebug){
        std::cout << "Etotal=" << EcurrentTotal << std::endl;
        std::cout << "Edebug=" << Edebug << std::endl;
        std::cout << "ENERGY OFF################################" << std::endl;
        return false;
    }

    std::cout << "iteration_pe=" << EcurrentTotal << std::endl;
    return true;
}

void GIPC::Integrate(SimulationSettings& stepSettings, GraphicsData* debugData){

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

    

    int MaxNewtonIterations = 100;
    int iteration = 0;
    double convergenceEpsilon = 0.0001;
    int totalCgIterations = 0;
    
    if(!TestEnergy(stepSettings)){
        std::cerr << "Energies did not match\n";
        //failedToConverge = true;
        //return;
    } 

    

    while(iteration < MaxNewtonIterations){

        bool analytic = true;
        if(analytic){
            initialGradient(stepSettings);
            springGradient(stepSettings);
            contactUtility->BoundaryGradient(stepSettings, X, GRADIENT);
            //contactUtility->EdgeBarrierGradient(stepSettings, X, EDGES, GRADIENT, debugData);

        }else{
            potentialEvaluator->PotentialGradient(
                GRADIENT,
                stepSettings, 
                gravity, 
                springStiffness, 
                ContactUtility::barrierStiffness, 
                barrierEpsilon, 
                X0, 
                X, 
                V0, 
                MASS, 
                DISTANCE, 
                EDGES
            );
        }

        
        newtonStep(stepSettings, &totalCgIterations);

        
        if(checkConvergence(stepSettings, convergenceEpsilon)){
            break;
        }

        iteration++;
        
        double minAlpha = 1e-5;
        double alpha = feasibleStepSize(stepSettings) * 0.99;
        double Abest = alpha;
        double Ebest = potentialEvaluator->TotalPotentialEnergy(
            "icpPotentialEnergy",
            stepSettings,
            gravity,
            springStiffness,
            ContactUtility::barrierStiffness,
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

            DispatchConfig finishNewtonConfig(NumVertices());
            finishNewtonConfig.Buffer(X);
            finishNewtonConfig.Buffer(DX);
            finishNewtonConfig.Buffer(X_FEASIBLE);

            finishNewtonConfig.Uniform("numVertices", NumVertices());
            finishNewtonConfig.Uniform("feasableStep", alpha);

            dispatcher->Dispatch("step_feasible.comp", finishNewtonConfig);


            double Etrial = potentialEvaluator->TotalPotentialEnergy(
                "icpPotentialEnergy",
                stepSettings,
                gravity,
                springStiffness,
                ContactUtility::barrierStiffness,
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
            std::cout << "Line search did not decrease energy\n";
        }else if(Ebest < Estart && lineIterDone > 0){
            std::cout << "Line search worked! ITERS="<< lineIterDone << "\n";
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


        bool printIterations = false;
        if(printIterations){
            std::cout << "GIPC: [timestep=" << timestep << ", elapsed=" << elapsedSec.count() << "s, newton=" << iteration << ", totalCg=" << totalCgIterations << "]" << std::endl;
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

    feasableStep = std::min(feasableStep, toiCalculator->MinBoundaryTOI(X, DX, boundary));
    //feasableStep = std::min(feasableStep, toiCalculator->MinEdgeTOI(X, DX, EDGES, barrierEpsilon));
    return feasableStep;
}

double maxAxis = 0.0;


void GIPC::newtonStep(SimulationSettings& stepSettings, int* totalCgIterations){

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
        return;
    }

    int maxConjugateGradientiterations = 100;
    int i = 0;


    while(i < maxConjugateGradientiterations){
        i++;

        bool analytic = true;
        if(analytic){
            initialAP(stepSettings); // sets AP values to inertal and gravity hessian, reset each iteration
            springAP(stepSettings); // add to AP
            contactUtility->BoundaryAP(stepSettings, X, P, AP);
            //contactUtility->EdgeBarrierAP(stepSettings, X, EDGES, P, AP);
        }else{
            potentialEvaluator->HessianVectorProduct(
                AP,
                P,
                stepSettings, 
                gravity, 
                springStiffness, 
                ContactUtility::barrierStiffness, 
                barrierEpsilon, 
                X0, 
                X, 
                V0, 
                MASS, 
                DISTANCE, 
                EDGES
            );
        }
/*
std::vector<double3> apAnal;
bufferManager->getData(AP, apAnal);

const std::string numAp = "numDifAp";
ComputeUtilities::ensureBuffer<double3>(numAp, (unsigned int)NumVertices(), bufferManager.get());

potentialEvaluator->HessianVectorProduct(
    numAp,
    P,
    stepSettings, 
    gravity, 
    springStiffness, 
    ContactUtility::barrierStiffness, 
    barrierEpsilon, 
    X0, 
    X, 
    V0, 
    MASS, 
    DISTANCE, 
    EDGES
);


std::vector<double3> apFin;
bufferManager->getData(numAp, apFin);

double analyticNorm2 = 0.0;
double diffNorm2 = 0.0;

for (int i = 0; i < static_cast<int>(apFin.size()); i++)
{
    double3 aPa = apAnal[i];
    double3 aPf = apFin[i];

    double dx = aPf.x - aPa.x;
    double dy = aPf.y - aPa.y;
    double dz = aPf.z - aPa.z;

    if(dx > maxAxis){
        maxAxis = dx;
    }

    if(dy > maxAxis){
        maxAxis = dy;
    }


    if(dz > maxAxis){
        maxAxis = dz;
    }

    analyticNorm2 +=
        aPa.x * aPa.x +
        aPa.y * aPa.y +
        aPa.z * aPa.z;

    diffNorm2 +=
        dx * dx +
        dy * dy +
        dz * dz;
}

double analyticNorm = std::sqrt(analyticNorm2);
double differenceNorm = std::sqrt(diffNorm2);

double relativeError =
    differenceNorm / std::max(analyticNorm, 1e-30);

// Only print meaningful differences
if (relativeError > 1e-4)
{
    std::cout << "\n===== HVP DIFFERENCE =====\n";
    std::cout << "Analytic ||AP||    : " << analyticNorm << "\n";
    std::cout << "Difference ||dAP|| : " << differenceNorm << "\n";
    std::cout << "Relative error     : " << relativeError << "\n";
    std::cout << "MAXAXIS     : " << maxAxis << "\n";
}
*/
        

        double pAp = ComputeUtilities::Double3Dot(
            dispatcher.get(), NumVertices(), P, AP);
        if(pAp <= 0.0)
        {
            // Hessian isn't positive definite.
            std::cout << "Hessian isn't positive definite!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;
            //break;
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

    if(i > maxConjugates){
        maxConjugates = i;
        std::cout << "max_cg=" << maxConjugates << std::endl;
    }

    *totalCgIterations += i;

    if(i >= maxConjugateGradientiterations){
        std::cerr << "Conjugate gradient not fully converged" << std::endl;
    }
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
