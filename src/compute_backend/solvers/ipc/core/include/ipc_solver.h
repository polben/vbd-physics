#pragma once


#include "barzilai_borwein_minimizer.h"
#include "linearizer.h"
#include "gradient_builder.h"
#include "gradient_descent_minimizer.h"
#include "hessian_module.h"
#include "ipc_utils.h"
#include "line_search.h"
#include "opengl_context.h"
#include "potential_builder.h"
#include "solver_base.h"
#include "solver_module.h"
#include "time_of_inversion.h"

#include <memory>
#include <unordered_map>
#include <vector>

enum SolverStatus{
    SUCCESS,
    ERROR,
    INDEFINITE,
    FINISHED
};

enum CGStrategy{
    CG,
    PCG,
    JPCG,
    J
};

class IpcSolver : public SolverBase{
public:
    IpcSolver(OpenglContext* ctx);
    ~IpcSolver() = default;

    void Integrate(SimulationSettings& stepSettings, GraphicsData* debugData) override;
    std::vector<dvec3> GrabNodes() const override;

    void printDispatchInformation(bool force = false);
    void printModuleInformation(bool force = false);

public:
    const int kMaxSolverIterations = 2000;
    static constexpr double kProgressAccuracy = 1e-5;

    // note: accuracy when solving Ax=b, with smaller accuracy, it still converges but much sooner
    // the newton iterations dont substantially change, worth investigating
    static constexpr double kLinearizerAccuracy = 1e-4;
    static constexpr bool kPerformLineSearch = true;

    // note: correction: it does improve convergence but only on bigger meshes apparently
    static constexpr CGStrategy cgStrategy = CGStrategy::PCG;
    static constexpr bool performPsdProjection = true;
    static constexpr bool cpuHessians = false;


public:
    IpcUtils* GetIpcUtils(){ return ipcUtils.get(); }
    PotentialBuilder* GetPotentialBuilder(){ return potentialBuilder.get(); }
    GradientBuilder* GetGradientBuilder(){ return gradientBuilder.get(); }
    HessianModule* GrabHessianModule(){ return hessianModule.get(); }

private:
    const bool kPrintDispatchInfo = false;
    const bool kPrintModuleInfo = true;
    const double kPrintInfoIntervalSec = 10.0;

    bool isDescent(const std::string gradient, const std::string step, double* firstOrderGain = nullptr);
    double feasibleRegion(std::string DIR, double safeStep);
    std::vector<double> evalEnergy(
        const std::string& X,
        const std::string& DIR,
        double stepSize,
        int numSamples,
        SimulationSettings& stepSettings);
    void checkConfiguration(const std::string& SEARCH_DIR, SimulationSettings& stepSettings);
    
    int maxNits = 0;
    int maxCGs = 0;

private:
    std::unique_ptr<IpcUtils> ipcUtils;
    std::unique_ptr<PotentialBuilder> potentialBuilder;
    std::unique_ptr<GradientBuilder> gradientBuilder;
    std::unique_ptr<HessianModule> hessianModule;
    std::unique_ptr<ConjugateGradientMinimizer> conjugateGradientMinimizer;
    std::unique_ptr<BarzilaiBorweinMinimizer> barzilaiBorweinMinimizer;
    std::unique_ptr<GradientDescentMinimizer> gradientMinimizer;
    std::unique_ptr<LineSearch> lineSearchModule;
    std::unique_ptr<TimeOfInversion> timeOfInversion;
    
    SolverStatus currentStatus = SolverStatus::SUCCESS;

    std::unordered_map<std::string, IpcModule*> moduleMap;
};