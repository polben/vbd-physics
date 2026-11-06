#include "line_search.h"
#include "compute_utilities.h"
#include "dispatch_config.h"
#include "ipc_solver.h"
#include "simulation_settings.h"
#include "solver_module.h"
#include "potential_builder.h"
#include <limits>
#include <vector>
#include <matplot/matplot.h>

LineSearch::LineSearch(IpcSolver* solver) : IpcModule(solver){

}

LineSearchEvaluation LineSearch::Search(const std::string& X, const std::string& DX, const std::string& GRADIENT, double alphaFalloff,
                        const SimulationSettings& stepSettings, PotentialBuilder* potentialBuilder, bool doLineSearch)
{
    startComputeDuration();

    double Einit = potentialBuilder->GpuPotentials(X, stepSettings);

    int numElements = BufferManager()->NumElements(X);

    ComputeUtilities::ensureBuffer<dvec3>(TRIAL_DX, numElements, BufferManager());
    ComputeUtilities::ensureBuffer<dvec3>(TRIAL_X, numElements, BufferManager());


    double alpha = 1.0;
    double Etrial = std::numeric_limits<double>::max();
    int iteration = 0;
    double trialDxInfNorm = std::numeric_limits<double>::max();
    std::vector<double> Elsit;

    const double directionalDerivative =
        ComputeUtilities::DotDvec3(
            Dispatcher(),
            numElements,
            GRADIENT,
            DX);


    while(true){
        DispatchConfig lineSearchTrialConfig(numElements);
        lineSearchTrialConfig.Buffer(X);
        lineSearchTrialConfig.Buffer(DX);
        lineSearchTrialConfig.Buffer(TRIAL_X);
        lineSearchTrialConfig.Buffer(TRIAL_DX);
        lineSearchTrialConfig.Uniform("numElements", (unsigned int)numElements);
        lineSearchTrialConfig.Uniform("alpha", (double)alpha);
        Dispatcher()->Dispatch("line_search_trial.comp", lineSearchTrialConfig);

        // note: this does not print, so no buffer modified
        /*std::vector<dvec3> trialXs;
        BufferManager()->getData(TRIAL_X, trialXs);*/

        Etrial = potentialBuilder->GpuPotentials(TRIAL_X, stepSettings);

        /*std::vector<dvec3> trialXs2;
        BufferManager()->getData(TRIAL_X, trialXs2);

        for(int i = 0; i < trialXs.size(); i++){
            if(trialXs[i].x != trialXs2[i].x || trialXs[i].y != trialXs2[i].y || trialXs[i].z != trialXs2[i].z){
                LOG_ERROR() << "ERRRRRRRUuR";
            }
        }*/

        Elsit.push_back(Etrial);

        // Armojo line search decrease

        // note: do not sclae TRIAL_DX by alpha again in armojo condition
        double armojoCondition = Einit + kC1 * alpha * directionalDerivative;

        if(Etrial <= armojoCondition){
            break;
        }

        trialDxInfNorm = ComputeUtilities::MaxLengthDvec3(
            Dispatcher(), numElements, TRIAL_DX);
        
        if(trialDxInfNorm <= kMinimumDxLength || !doLineSearch){
            if(doLineSearch){
                endComputeDuration();
                return LineSearchEvaluation(iteration, false, alphaFalloff, alpha, trialDxInfNorm, Einit, Etrial, Elsit);
            }else{
                endComputeDuration();
                return LineSearchEvaluation(iteration, true, alphaFalloff, alpha, trialDxInfNorm, Einit, Etrial, Elsit);
            }
        }

        alpha *= alphaFalloff;

        iteration++;
    }

    endComputeDuration();

    return LineSearchEvaluation(iteration, true, alphaFalloff, alpha, trialDxInfNorm, Einit, Etrial, Elsit);
}


void LineSearch::ScaleDX(const std::string& DX, double alpha){

    ComputeUtilities::MultiplyDvec3(DX, alpha, Dispatcher());

}

void LineSearch::EvaluateEnergyAlongDirection(
    const std::string& X,
    const std::string& DX,
    int N,
    double delta,
    const SimulationSettings& stepSettings,
    PotentialBuilder* potentialBuilder)
{
    if (N <= 0) {
        throw std::invalid_argument("N must be positive");
    }

    startComputeDuration();

    int numElements = BufferManager()->NumElements(X);

    ComputeUtilities::ensureBuffer<dvec3>(
        TRIAL_DX, numElements, BufferManager());

    ComputeUtilities::ensureBuffer<dvec3>(
        TRIAL_X, numElements, BufferManager());

    std::vector<double> alphas;
    std::vector<double> energies;

    alphas.reserve(N);
    energies.reserve(N);

    for (int i = 0; i < N; ++i) {

        double alpha = (N == 1)
            ? 0.0
            : -delta + 2.0 * delta * i / (N - 1);

        DispatchConfig config(numElements);

        config.Buffer(X);
        config.Buffer(DX);
        config.Buffer(TRIAL_X);
        config.Buffer(TRIAL_DX);

        config.Uniform("numElements", (unsigned int)numElements);
        config.Uniform("alpha", alpha);

        Dispatcher()->Dispatch("line_search_trial.comp", config);

        double energy = potentialBuilder->GpuPotentials(
            TRIAL_X, stepSettings);

        alphas.push_back(alpha);
        energies.push_back(energy);
    }

    endComputeDuration();

    // Output directory
    const char* home = std::getenv("HOME");

    if (!home) {
        throw std::runtime_error("HOME environment variable not set");
    }

    namespace fs = std::filesystem;

    fs::path outputPath = fs::path(home) / "line.svg";
    fs::path dataPath = fs::temp_directory_path() / "line_search.dat";
    fs::path scriptPath = fs::temp_directory_path() / "line_search.gnuplot";

    // Write plot data
    {
        std::ofstream file(dataPath);

        if (!file) {
            throw std::runtime_error("Could not create plot data file");
        }

        for (size_t i = 0; i < alphas.size(); ++i) {
            file << alphas[i] << " " << energies[i] << "\n";
        }
    }

    // Write gnuplot script
    {
        std::ofstream file(scriptPath);

        if (!file) {
            throw std::runtime_error("Could not create gnuplot script");
        }

        file << "set terminal svg size 1000,700 standalone\n";
        file << "set output '" << outputPath.string() << "'\n";

        file << "set title 'Energy along search direction'\n";
        file << "set xlabel 'Alpha'\n";
        file << "set ylabel 'Energy'\n";

        file << "set grid\n";
        file << "set key off\n";

        file << "plot '" << dataPath.string()
             << "' using 1:2 with linespoints "
             << "linewidth 2 pointtype 7 pointsize 0.8\n";

        file << "unset output\n";
    }

    // Execute gnuplot
    int result = std::system(
        ("gnuplot \"" + scriptPath.string() + "\"").c_str()
    );

    // Cleanup temporary files
    fs::remove(dataPath);
    fs::remove(scriptPath);

    if (result != 0) {
        throw std::runtime_error("Gnuplot failed to generate SVG");
    }
}
