#include "ipc_solver.h"
#include "activate_context.h"
#include "barzilai_borwein_minimizer.h"
#include "compute_buffer_manager.h"
#include "compute_utilities.h"
#include "linearizer.h"
#include "double_math.h"
#include "gradient_builder.h"
#include "gradient_descent_minimizer.h"
#include "hessian_module.h"
#include "ipc_potentials.h"
#include "line_search.h"
#include "potential_builder.h"
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>
#include "logging.h"
#include "simulation_settings.h"
#include "solver_module.h"
#include "sparse_matrix_vector.h"
#include "time_of_inversion.h"



IpcSolver::IpcSolver(OpenglContext* ctx) : SolverBase(ctx){

    ActivateContext act(ctx);

    this->ipcUtils = std::make_unique<IpcUtils>(this);
    this->potentialBuilder = std::make_unique<PotentialBuilder>(this);
    this->gradientBuilder = std::make_unique<GradientBuilder>(this);
    this->hessianModule = std::make_unique<HessianModule>(this);
    
    this->conjugateGradientMinimizer = std::make_unique<ConjugateGradientMinimizer>(this);
    this->barzilaiBorweinMinimizer = std::make_unique<BarzilaiBorweinMinimizer>(this);
    this->gradientMinimizer = std::make_unique<GradientDescentMinimizer>(this);
    this->lineSearchModule = std::make_unique<LineSearch>(this);
    this->timeOfInversion = std::make_unique<TimeOfInversion>(this);
    
    moduleMap = {
        {"conjugateGradients", conjugateGradientMinimizer.get()},
        {"barzilaiBorweinMinimizer", barzilaiBorweinMinimizer.get()},
        {"gradientMinimizer", gradientMinimizer.get()},
        {"lineSearchModule", lineSearchModule.get()},
        {"timeOfInversion", timeOfInversion.get()},
        {"ipcUtils", ipcUtils.get()},
        {"potentialBuilder", potentialBuilder.get()},
        {"gradientBuilder", gradientBuilder.get()},
        {"hessianModule", hessianModule.get()},
        {"sparseMatrixVectorCG", (IpcModule*)conjugateGradientMinimizer.get()->GetSparseMVOperator()},
    };


    std::cout << std::fixed << std::setprecision(32);
    std::cerr << std::fixed << std::setprecision(32);


    bool loadMesh = false;
    if(loadMesh){
        bodyid bodyId;
        loadTetMesh(SimulationContainer::kTestMeshName, bodyId, 
            float3(0, 2, 0), quaternion::fromAxisAngle(float3::Z, 0.0));
    }
}


void IpcSolver::Integrate(SimulationSettings& stepSettings, GraphicsData* debugData){
   
    // todo: reorder nodes for hessian, pipelined cg, spd projection, Ax=b

    const auto start = std::chrono::steady_clock::now();

    if(currentStatus != SolverStatus::SUCCESS){
        return;
    }

    int numElements = BufferManager()->NumElements(POSITION);

    if(numElements <= 0){
        return;
    }

    ipcUtils->InitTimestep(POSITION, INFO);


    int solverIteration = 0;

    std::vector<double> gradientInfNorms;
    std::vector<double> proposedStepInfNorms;

    while(solverIteration < kMaxSolverIterations){

        // check for stationary point
        const std::string GRADIENT = gradientBuilder->GrabGradient();
        gradientBuilder->GpuGradients(stepSettings);

        double gradientInfNorm = ComputeUtilities::MaxLengthDvec3(
            Dispatcher(), numElements, GRADIENT);
        gradientInfNorms.push_back(gradientInfNorm);
        
        if(gradientInfNorm <= kProgressAccuracy){
            // reaching a stationary-point
            currentStatus = SolverStatus::SUCCESS;
            break;
        }

        const std::string DESCENT_DIRECTION = "ipcSolverNegativeIpcGradient";
        gradientBuilder->Negate(GRADIENT, DESCENT_DIRECTION);

        const std::string kTMP_COMPACT_PRECONDITIONER = "ipcSolverTmpCompactPreconditioner";
        const std::string kTMP_LU = "ipcSolverTmpLu";
        const std::string kCOMPACT_HESSIANS = "ipcSolverCompactHessians";
        const std::string kEXPANDED_HESSIANS = "ipcSolverExpandedHessians";

        
        if(!cpuHessians){
            hessianModule->GpuHessians(stepSettings, kEXPANDED_HESSIANS);

            if(performPsdProjection){
                hessianModule->ProjectToPsdGpu(kEXPANDED_HESSIANS);
            }
            
            hessianModule->ContractHessians(kEXPANDED_HESSIANS, kCOMPACT_HESSIANS);
            hessianModule->GpuInverseDiagonal(numElements, kCOMPACT_HESSIANS, kTMP_COMPACT_PRECONDITIONER);
            hessianModule->GpuLUFactorize(kCOMPACT_HESSIANS, kTMP_LU);
        }else{
            auto elementHessians = hessianModule->CpuHessians(stepSettings);
            ComputeUtilities::ensureBuffer<idmat3>(kEXPANDED_HESSIANS, elementHessians.size(), BufferManager());
            BufferManager()->setData(kEXPANDED_HESSIANS, elementHessians);

            if(performPsdProjection){
                // note: this is pretty close to eigen variant
                hessianModule->ProjectToPSDCpuShared(elementHessians);
            }

            const auto& compactHessian = hessianModule->ContractHessiansCpu(elementHessians);

            // note: todo: unified buffer type for cpu and gpu buffers
            ComputeUtilities::ensureBuffer<idmat3>(kCOMPACT_HESSIANS, compactHessian.size(), BufferManager());
            BufferManager()->setData(kCOMPACT_HESSIANS, compactHessian);

            const auto& invDiagCpu = hessianModule->CpuInverseDiagonal(compactHessian);
            const auto& luCpu = hessianModule->CpuInverseDiagonal(compactHessian);
            
            ComputeUtilities::ensureBuffer<idmat3>(kTMP_COMPACT_PRECONDITIONER, invDiagCpu.size(), BufferManager());
            ComputeUtilities::ensureBuffer<idmat3>(kTMP_LU, luCpu.size(), BufferManager());
            BufferManager()->setData(kTMP_COMPACT_PRECONDITIONER, invDiagCpu);
            BufferManager()->setData(kTMP_LU, luCpu);
        }

        static bool snapshot = false;
        if(!snapshot){
            snapshot = true;
            std::vector<idmat3> hessians;
            BufferManager()->getData(kEXPANDED_HESSIANS, hessians);
            LOG_WARN() << "[IpcSolver::Integrate] created sparsity snapshot";
            hessianModule->CreateHessianImage(hessians);
        }

        // Hdx = -g, conjugate gradients
        std::string NEWTON_DIRECTION = conjugateGradientMinimizer->GetDX();
        
        SolutionStatus solutionStatus;
        unsigned int cgIterations = 0;
        
        switch(cgStrategy){
            case CGStrategy::CG: {

                solutionStatus = conjugateGradientMinimizer->Solve(
                    kCOMPACT_HESSIANS, 
                    DESCENT_DIRECTION,
                    kLinearizerAccuracy, 3000, &cgIterations);

                break;
            }

            case CGStrategy::PCG: {
                

                bool pseudoInverse = false;

                if(pseudoInverse){
                    std::vector<idmat3> expandedElementHessians;
                    BufferManager()->getData(kEXPANDED_HESSIANS, expandedElementHessians);

                    const auto& compactHessians = hessianModule->ContractHessiansCpu(expandedElementHessians);
                    const auto& compactInvDiag = hessianModule->CpuInverseDiagonal(compactHessians);

                    LOG_DEBUG() << "performing pseudo inverse";
                    std::vector<idmat3> compactPreconditioner = compactInvDiag;

                    

                    ComputeUtilities::ensureBuffer<idmat3>(kTMP_COMPACT_PRECONDITIONER, compactPreconditioner.size(), BufferManager());
                    BufferManager()->setData(kTMP_COMPACT_PRECONDITIONER, compactPreconditioner);

                }


                SortedMatrixPointer sortedPreconditioner("ipcSortedPreconditioner");
                conjugateGradientMinimizer->GetSparseMVOperator()->SortMatrix(kTMP_COMPACT_PRECONDITIONER, sortedPreconditioner);


                solutionStatus = conjugateGradientMinimizer->SolvePCG(
                    kCOMPACT_HESSIANS, 
                    sortedPreconditioner, 
                    DESCENT_DIRECTION,
                    kLinearizerAccuracy, 3000, &cgIterations);

                break;
            }

            case CGStrategy::JPCG: {

                solutionStatus = conjugateGradientMinimizer->SolveJPCG(
                    kCOMPACT_HESSIANS,
                    kTMP_COMPACT_PRECONDITIONER,
                    kTMP_LU,
                    DESCENT_DIRECTION,
                    kLinearizerAccuracy, 2000, &cgIterations);

                
                break;
            }

            case CGStrategy::J: {
                
                solutionStatus = conjugateGradientMinimizer->SolveJacobi(
                    kCOMPACT_HESSIANS,
                    kTMP_COMPACT_PRECONDITIONER,
                    kTMP_LU,
                    DESCENT_DIRECTION,
                    kLinearizerAccuracy, 3000, &cgIterations, false);

                
                break;
            }

            default: {

                LOG_ERROR() << "Unknown CG strategy";
                currentStatus = SolverStatus::FINISHED;

                return;
            }
        }
         
        if(cgIterations > maxCGs){
            maxCGs = cgIterations;
        }

        if (solutionStatus == SolutionStatus::PARTIAL) {
            LOG_WARN_THROTTLE(2000) << "[IpcSolver::Integrate] CG returned a partial solution";
        }

        if(solutionStatus == SolutionStatus::FAILURE){
            LOG_ERROR() << "[IpcSolver::Integrate] Conjugate Gradient failed, nit=" << solverIteration;
            currentStatus = SolverStatus::ERROR;
            return;
        }

        
        constexpr double kStepScale = 0.9;

        // feasible region newton
        feasibleRegion(NEWTON_DIRECTION, kStepScale);

        const auto& lineSearchResultNewton 
            = lineSearchModule->Search(ipcUtils->GetX(), NEWTON_DIRECTION, GRADIENT, 
                0.5, stepSettings, potentialBuilder.get(), kPerformLineSearch);

        if(!lineSearchResultNewton.GrabSuccess()){
           
            double feasibleGradientStep = feasibleRegion(DESCENT_DIRECTION, kStepScale);

            const auto& lineSearchResultGradient 
                = lineSearchModule->Search(ipcUtils->GetX(), DESCENT_DIRECTION, GRADIENT, 
                    0.5, stepSettings, potentialBuilder.get(), kPerformLineSearch);

            if(!lineSearchResultGradient.GrabSuccess()){
                

                double firstOrderEnergyGain = std::numeric_limits<double>::min();
                // negative gradient * gradient
                bool firstOrderDescent = isDescent(DESCENT_DIRECTION, GRADIENT, 
                    &firstOrderEnergyGain);

                if(!firstOrderDescent){
                    LOG_ERROR() << "[IpcSolver::LineSearch] line search in non-descent direction";
                }else{
                    LOG_DEBUG() << "[IpcSolver::LineSearch] line search in descent direction";
                }

                

                if(firstOrderEnergyGain >= 0){
                    LOG_ERROR() << "[IpcSolver::LineSearch] -gradient is not a first order descent direction";
                    LOG_ERROR() << "[IpcSolver::LineSearch] -gradient * gradient=" << firstOrderEnergyGain;
                }else{
                    LOG_DEBUG() << "gradient is DESCENT";
                }
                
                LOG_DEBUG() << "[IpcSolver::LineSearch] -gradient * gradient=" << firstOrderEnergyGain;
                LOG_DEBUG() << "[IpcSolver::LineSearch] feasibleGradientStepLength=" << feasibleGradientStep;

                double gradientInfNorm = ComputeUtilities::MaxLengthDvec3(Dispatcher(), numElements, GRADIENT);
                LOG_DEBUG() << "[IpcSolver::LineSearch] gradientInfNorm (inf-norm)=" << gradientInfNorm;

                double gDescentInfNorm = ComputeUtilities::MaxLengthDvec3(Dispatcher(), numElements, DESCENT_DIRECTION);
                LOG_DEBUG() << "[IpcSolver::LineSearch] gDescentInfNorm (inf-norm)=" << gDescentInfNorm;

                LOG_ERROR() << "[IpcSolver::LineSearch] Neither the newton nor the gradient direction can decrease energy";

                LOG_ERROR() << "[IpcSolver::Integrate] Newton line search failed to decrease energy";
                lineSearchResultNewton.PrintInfo();

                LOG_ERROR() << "[IpcSolver::Integrate] Gradient line search failed to decrease energy";
                lineSearchResultGradient.PrintInfo();



                LOG_DEBUG() << "Checking configuration";
                checkConfiguration(DESCENT_DIRECTION, stepSettings);
                LOG_DEBUG() << "/Checking configuration";

                currentStatus = SolverStatus::ERROR;

                LOG_WARN() << "[IpcSolver::Integrate] creating energy snapshot along descent direction";
                lineSearchModule->EvaluateEnergyAlongDirection(
                    ipcUtils->GetX(), 
                    DESCENT_DIRECTION, 
                    1000, 
                    1e-2, 
                    stepSettings, 
                    potentialBuilder.get()
                );

                break;

            }else{
                LOG_WARN() << "[IpcSolver::LineSearch] Gradient descent fallback performed";
            }

        }

        const auto& LINE_DX = lineSearchModule->GrabTrialDX();
        
        ComputeUtilities::AddDvec3(Dispatcher(), LINE_DX, ipcUtils->GetX());

        solverIteration++;
    }

    if(solverIteration >= kMaxSolverIterations){
        currentStatus = SolverStatus::INDEFINITE;
    }
    
    switch (currentStatus) {
        case SolverStatus::SUCCESS:
            ipcUtils->FinishTimestep(POSITION, ipcUtils->GetX(), VELOCITY, INFO, stepSettings);
            break;
        case SolverStatus::INDEFINITE:
            LOG_ERROR() << "[IpcSolver::Integrate] maximum solver iterations reached";
        case SolverStatus::ERROR:
            {
                LOG_ERROR() << "[IpcSolver::Integrate] Solver status failure";
                LOG_ERROR() << "[IpcSolver::Integrate] Solver energies:";


                for(int i = 0; i < gradientInfNorms.size(); i++){
                    LOG_ERROR() << "[IpcSolver::Integrate] nit=" << i << ", G(inf-norm)=" << gradientInfNorms[i];
                }

                for(int i = 0; i < proposedStepInfNorms.size(); i++){
                    LOG_ERROR() << "[IpcSolver::Integrate] nit=" << i << ", DX-newton(inf-norm)=" << proposedStepInfNorms[i];
                }

            }

            break;
        case SolverStatus::FINISHED:
            LOG_INFO() << "[IpcSolver::Integrate] finished";
            break;
    }

    if(solverIteration > maxNits){
        maxNits = solverIteration;
    }
    
    if(currentStatus == SolverStatus::SUCCESS){
        LOG_INFO_THROTTLE(1000) << "[IpcSolver::/Integrate] current_nits=" << solverIteration
            << ", max_nits=" << maxNits << ", max_cg=" << maxCGs;
    }

    if(currentStatus != SolverStatus::SUCCESS){
        LOG_ERROR() << "[IpcSolver::Integrate] Halting solver, error occured, last nits=" << solverIteration;
    }

    const auto end = std::chrono::steady_clock::now();

    const auto duration =
        std::chrono::duration_cast<std::chrono::milliseconds>(end - start);

    static double maxFrameDur = 0.0;
    double frameDur = duration.count() / 1000.0;
    if(frameDur > maxFrameDur){
        maxFrameDur = frameDur;
        LOG_DEBUG() << "[IpcSolver::Inetgrate] maxFrameTime=" << maxFrameDur << "s";
    }else{
        LOG_DEBUG_THROTTLE(5000) << "[IpcSolver::Inetgrate] maxFrameTime=" << std::setprecision(2) << maxFrameDur << "s";
    }

    LOG_DEBUG_THROTTLE(5000) << "[IpcSolver::Inetgrate] System composition";
    LOG_DEBUG_THROTTLE(5000) << "[IpcSolver::Inetgrate] positions=" << numElements;
    LOG_DEBUG_THROTTLE(5000) << "[IpcSolver::Inetgrate] springs=" << bufferManager->NumElements(DISTANCE);
    LOG_DEBUG_THROTTLE(5000) << "[IpcSolver::Inetgrate] tetras=" << bufferManager->NumElements(TETRAS);

    if(kPrintModuleInfo){
        printModuleInformation();
    }

    if(kPrintDispatchInfo){
        printDispatchInformation();
    }
}


double IpcSolver::feasibleRegion(std::string DIR, double alpha){

    
    
    // time of inversions
    double feasibleStep = 1.0;

    if(SimulationSettings::doVolume){
        feasibleStep = 
            std::min(feasibleStep, timeOfInversion->EarliestTimeOfInversion(ipcUtils->GetX(), DIR, TETRAS));
    }


    // collisions
    // todo: collisions


    feasibleStep *= alpha;

    if(feasibleStep < 1e-12){
        LOG_WARN() << "maximum feasible step is extremally small, safeStep=" << feasibleStep;
    }
    
    ComputeUtilities::MultiplyDvec3(DIR, feasibleStep, Dispatcher());

    return feasibleStep;
}

std::vector<dvec3> IpcSolver::GrabNodes() const {
    std::vector<dvec3> currentX;
    BufferManager()->getData(ipcUtils->GetX(), currentX);
    return currentX;
}

bool IpcSolver::isDescent(const std::string gradient, const std::string step, double* firstOrderGain){

    int numG = BufferManager()->NumElements(gradient);
    int numS = BufferManager()->NumElements(step);

    if(numG != numS){
        std::cerr << "[SystemEval] isDescent invalid parameters" << std::endl;
        return false;
    }

    double firstOrderDescent = ComputeUtilities::DotDvec3(Dispatcher(), numG, 
        gradient, step);

    if(firstOrderGain){
        *firstOrderGain = firstOrderDescent;
    }

    if(firstOrderDescent < 0){
        return true;
    }


    return false;
}

std::vector<double> IpcSolver::evalEnergy(
    const std::string& X,
    const std::string& DIR,
    double stepSize,
    int numSamples,
    SimulationSettings& stepSettings)
{
    if (numSamples <= 0) {
        throw std::invalid_argument(
            "evalEnergy: numSamples must be positive");
    }

    if (!std::isfinite(stepSize) || stepSize <= 0.0) {
        throw std::invalid_argument(
            "evalEnergy: stepSize must be finite and positive");
    }

    const int numElements = BufferManager()->NumElements(X);

    if (BufferManager()->NumElements(DIR) != numElements) {
        throw std::invalid_argument(
            "evalEnergy: X and DIR must have the same number of elements");
    }

    const std::string TRIAL_X_IPC =
        "ipcSolverTrialPositionEnergyEval";

    const std::string TRIAL_DX_IPC =
        "ipcSolverTrialPositionDeltaEnergyEval";

    ComputeUtilities::ensureBuffer<dvec3>(
        TRIAL_X_IPC, numElements, BufferManager());

    ComputeUtilities::ensureBuffer<dvec3>(
        TRIAL_DX_IPC, numElements, BufferManager());

    std::vector<double> samples;
    samples.reserve(static_cast<std::size_t>(numSamples));

    // Center the samples around alpha = 0.
    const double center = 0.5 * static_cast<double>(numSamples - 1);

    for (int i = 0; i < numSamples; ++i) {

        // Compute alpha directly to avoid cumulative floating-point error.
        const double trialAlpha =
            (static_cast<double>(i) - center) * stepSize;

        ComputeUtilities::CopyDvec3(
            X, TRIAL_X_IPC, Dispatcher());

        ComputeUtilities::CopyDvec3(
            DIR, TRIAL_DX_IPC, Dispatcher());

        ComputeUtilities::MultiplyDvec3(
            TRIAL_DX_IPC, trialAlpha, Dispatcher());

        ComputeUtilities::AddDvec3(
            Dispatcher(), TRIAL_DX_IPC, TRIAL_X_IPC);

        const double Ecurrent =
            potentialBuilder->GpuPotentials(
                TRIAL_X_IPC, stepSettings);

        samples.push_back(Ecurrent);

        
    }

    return samples;
}

void IpcSolver::checkConfiguration(const std::string& SEARCH_DIR, SimulationSettings& stepSettings){

    // check for volume inversion

    double minVolume = std::numeric_limits<double>::max();

    std::vector<tetrahedron> tets;
    GrabTetrahedron(tets);
    std::vector<dvec3> pos;
    GetPositions(pos);

    for(const auto& tet:tets){
        dvec3 v0 = pos[tet.v0];
        dvec3 v1 = pos[tet.v1];
        dvec3 v2 = pos[tet.v2];
        dvec3 v3 = pos[tet.v3];

        double vol = SharedMath::signed_tetrahedron_volume(v0,v1,v2,v3);

        if(vol < minVolume){
            minVolume = vol;
        }
    }

    LOG_WARN() << "minVolume=" << minVolume;
    if(minVolume <= 0){
        LOG_ERROR() << "inversionMinVolume=" << minVolume;
    }

    double sampleSpacing = 1e-3;
    int numSamples = 101;

    const auto& Eeval = evalEnergy(ipcUtils->GetX(), SEARCH_DIR , sampleSpacing, numSamples, stepSettings);
             
    LOG_DEBUG() << "[IpcSolver::checkConfiguration] energy eval along " << SEARCH_DIR << ", sampleSpacing=" << sampleSpacing << ", numSamples=" << numSamples;
    for (size_t i = 0; i < Eeval.size(); ++i) {
        std::cout << Eeval[i] << "," << std::endl;
    }
}

void IpcSolver::printDispatchInformation(bool force){

    static std::chrono::steady_clock::time_point lastPrintInformation = std::chrono::steady_clock::now();

    const auto& now = std::chrono::steady_clock::now();

    if(std::chrono::duration_cast<std::chrono::seconds>(now - lastPrintInformation).count() > kPrintInfoIntervalSec || force){
        lastPrintInformation = now;
    }else{
        return;
    }

    const auto& dispatchInfoMap = dispatcher->GetDispatchInfoMap();

    std::vector<std::pair<std::string, const DispatchInfo*>> sorted;
    sorted.reserve(dispatchInfoMap.size());

    for (const auto& [name, dispatchInfo] : dispatchInfoMap) {
        sorted.emplace_back(name, &dispatchInfo);
    }

    std::sort(sorted.begin(), sorted.end(),
        [](const auto& a, const auto& b) {
            return a.second->totalExecutionTimeMs > b.second->totalExecutionTimeMs;
        });

    LOG_INFO() << "[IpcSolver::printDispatchInformation] Dispatch statistics";

    for (const auto& [name, dispatchInfo] : sorted) {
        LOG_INFO() << " | "
            << "name=" << name
            << ", dispatched=" << std::setprecision(7) << dispatchInfo->numInvocations
            << ", avgTime=" << dispatchInfo->avgExecutionTimeMs << "ms" << std::setprecision(2)
            << ", total=" << dispatchInfo->totalExecutionTimeMs / 1000.0 << "s";
    }

}

void IpcSolver::printModuleInformation(bool force){

    static std::chrono::steady_clock::time_point lastPrintModule = std::chrono::steady_clock::now();

    const auto& now = std::chrono::steady_clock::now();

    if(std::chrono::duration_cast<std::chrono::seconds>(now - lastPrintModule).count() > kPrintInfoIntervalSec || force){
        lastPrintModule = now;
    }else{
        return;
    }

    LOG_INFO() << "[IpcSolver::printModuleInformation] Module compute statistics";

    std::vector<const std::string*> inactiveModules;

    for(const auto& [name, module] : moduleMap){

        if(module == nullptr){
            LOG_INFO() << name << " - nullptr";
            continue;
        }

        if(module->GrabComputeTime() > 0.0){
            LOG_INFO()
                                    << " | " << name
                                    << ", total=" << std::setprecision(3) << module->GrabComputeTime() / 1000.0 << "s "
                                    << ", min=" << module->GrabMinComputeTime() << "ms"
                                    << ", max=" << module->GrabMaxComputeTime() << "ms";
        }else{
            inactiveModules.push_back(&name);
        }
    }

    std::string inactiveString;
    for(const auto& str : inactiveModules){
        inactiveString += (*str + ", ");
    }
    inactiveString = inactiveString.substr(0, inactiveString.size() - 2);

    LOG_INFO() << " |    inactive modules [" << inactiveString << "]";
}