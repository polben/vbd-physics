#pragma once


#include "potential_builder.h"
#include "solver_module.h"
#include <string>

class LineSearchEvaluation{
public:
    LineSearchEvaluation(int itersDone, bool success, 
                         double alphaFalloff, double finalAlpha, 
                         double finalDisplacement,
                         double Ecurrent, double Etrial){
        this->iterationsDone = itersDone;
        this->success = success;
        this->alphaFalloff = alphaFalloff;
        this->finalAlpha = finalAlpha;
        this->finalDisplacement = finalDisplacement;
        this->Ecurrent = Ecurrent;
        this->Etrial = Etrial;
    }
  
    const int& GrabIterations() const{ return iterationsDone; }
    const bool& GrabSuccess() const{ return success; }
    const double& GrabFinalAlpha() const{ return finalAlpha; }
    const double& GrabAlphaFalloff() const{ return alphaFalloff; }
    const double& GrabFinalDisplacement() const{ return finalDisplacement; }
    const double GrabEnergyDifference() const{ return Ecurrent - Etrial; }
    const double& GrabEcurrent() const{ return Ecurrent; }
    const double& GrabEtrial() const{ return Etrial; }

    void PrintInfo() const {
        if(!success){
            std::cout << "[LineSearch::Info] [Failure] iterations=" << iterationsDone << ", alphaFalloff=" << alphaFalloff << ", finalAlpha=" << finalAlpha << ", finalDisplacement=" << finalDisplacement << std::endl;
        }else if(iterationsDone > 0){
            std::cout << "[LineSearch::Info] [Success] iterations=" << iterationsDone<< ", energy_difference=" << GrabEnergyDifference() << ", Ecurrent=" << GrabEcurrent() << ", Etrial=" << GrabEtrial() << std::endl;
        }
    }

private:
    int iterationsDone;
    bool success;
    double alphaFalloff;
    double finalAlpha;
    double finalDisplacement;
    double Ecurrent;
    double Etrial;
};

class LineSearch : public IpcModule{
public:
    LineSearch(IpcSolver* baseSolver);

    [[nodiscard]]
    LineSearchEvaluation Search(const std::string& X, const std::string& DX, double alphaFalloff,
                const SimulationSettings& stepSettings, PotentialBuilder* potentialBuilder, bool doLineSearch = true);

    void ScaleDX(const std::string& DX, double alpha);

public:
    const std::string& GrabTrialDX () const { return TRIAL_DX; }
    const std::string& GrabTrialX () const { return TRIAL_X; }
private:
    static constexpr double kMinimumDxLength = 1e-12;

private:
    std::string TRIAL_DX = "lineSearchTrialDX";
    std::string TRIAL_X = "lineSearchTrialX";
};