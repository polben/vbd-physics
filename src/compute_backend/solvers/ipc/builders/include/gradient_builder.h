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

    void ResetGradient(int numElements);
    void CombineGradients(int numElements);

    void InertalGradient(double deltatime);
    void GravityGradient(double deltatime, dvec3 gravity);
    void SpringGradient(double deltatime, double springStiffness);
    void VolumeGradient(const std::string& X, const std::string& TETS, double deltatime, double volumeStiffness);
    void VolumeBarrierGradient(const std::string& X, const std::string& TETS, double deltatime, double volumebarrierepsilon, double volumebarrierstiffness);
    void GroundFieldGradient(double deltatime, double groundHeight, double groundStiffness);
    void GrabGradient(const std::string& X, const std::string& GRAB_CONSTRAINTS, double deltatime, double grabstiffness);
    
    void ContractGradients(std::string& SRC_GRADIENTS, std::string& ORDERING, std::string& RANGES, const std::string& DST_GRADIENTS);

    void Negate(const std::string& GRADIENT, const std::string& DESCENT_BUFFER);

    std::string GetPotentialGradient() { return POTENTIAL_GRADIENT; }
    std::string GetBarrierGradient() { return BARRIER_GRADIENT; }
    std::string GetIpcGradient() { return COMBINED_GRADIENT; }
private:
    std::string POTENTIAL_GRADIENT = "potentialGradientBuffer";
    std::string BARRIER_GRADIENT = "barrierGradientBuffer";
    std::string COMBINED_GRADIENT = "combinedGradientBuffer";

    std::string TMP_GRADIENT = "gradientBuilderTmpGradients";

    
};