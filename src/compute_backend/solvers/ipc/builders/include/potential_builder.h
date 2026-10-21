#pragma once


#include "double_math.h"
#include "ipc_utils.h"
#include "simulation_settings.h"
#include "solver_module.h"


class PotentialBuilder : public IpcModule{
public:
    PotentialBuilder(IpcSolver* solver);

    // so we can mock in gmock
    virtual ~PotentialBuilder() = default;

    virtual double GpuPotentials(const std::string& X, const SimulationSettings& stepSettings);
    virtual double FastGpuPotentials(const std::string& X, const SimulationSettings& stepSettings);
    double CpuPotentials(const std::string& X, const SimulationSettings& stepSettings);

    [[nodiscard]]
    double InertalPotential(const std::string& X, double deltatime);
    [[nodiscard]]
    double GravityPotential(const std::string& X, double deltatime, dvec3 gravity);
    [[nodiscard]]
    double SpringPotential(const std::string& X, double deltatime, double springStiffness);
    [[nodiscard]]
    double VolumePotential(const std::string& X, const std::string& TETS, double deltatime, double volumeStiffness);
    [[nodiscard]]
    double VolumeBarrierPotential(const std::string& X, const std::string& TETS, double deltatime, double volumebarrierepsilon, double volumebarrierstiffness);
    [[nodiscard]]
    double GroundFieldPotential(const std::string& X, double deltatime, double groundHeight, double groundStiffness);
    [[nodiscard]]
    double GrabPotential(const std::string& X, const std::string& GRAB_CONSTRAINTS, double deltatime, double grabstiffness);

public:
    const std::string& GetTmpPotentials(){
        return kTMP_POTENTIALS;
    }

private:
    const std::string kTMP_POTENTIALS = "potentialBuilderPotentialEnergy";

};