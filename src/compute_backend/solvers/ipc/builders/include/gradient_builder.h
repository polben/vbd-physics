#pragma once


#include "double_math.h"
#include "solver_module.h"

#include <string>

class SimulationSettings;
class SolverBase;

// note: important: atomic operations dont work on doubles (64 bits) or larger types
// locks can be used to lock larger datatypes but explicit in-shader bufferSync() is required for it to work reliably, which is slow
// todo: add tests that show that this really is the case

class GradientBuilder : public IpcModule{
public:
    GradientBuilder(IpcSolver* baseSolver);

    void GpuGradients(const SimulationSettings& stepSettings);
    void CpuGradients(const SimulationSettings& stepSettings);

    void ContractGradients(const std::string& SRC_GRADIENTS, std::string& ORDERING, std::string& RANGES, const std::string& DST_GRADIENTS);

    void Negate(const std::string& GRADIENT, const std::string& DESCENT_BUFFER);

    std::string GrabGradient() { return kENERGY_GRADIENT; }
    std::string GrabTempGradient() { return kTMP_GRADIENT; }
private:
    std::string kENERGY_GRADIENT = "gradientBuilderEnergyGradient";
    std::string kTMP_GRADIENT = "gradientBuilderTmpGradients";

    
};