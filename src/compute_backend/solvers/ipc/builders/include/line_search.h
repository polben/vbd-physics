#pragma once


#include "gradient_builder.h"
#include "potential_builder.h"
#include "solver_module.h"
#include <string>
#include <vector>

class LineSearchEvaluation{
public:
    LineSearchEvaluation(int itersDone, bool success, 
                         double alphaFalloff, double finalAlpha, 
                         double smallestTrialInfNorm,
                         double Einit, double Efinal,
                         const std::vector<double>& searchedEnergies){
        this->iterationsDone = itersDone;
        this->success = success;
        this->alphaFalloff = alphaFalloff;
        this->finalAlpha = finalAlpha;
        this->smallestTrialInfNorm = smallestTrialInfNorm;
        this->Einit = Einit;
        this->Efinal = Efinal;
        this->searchedEnergies = searchedEnergies;

    }
  
    const int& GrabIterations() const{ return iterationsDone; }
    const bool& GrabSuccess() const{ return success; }
    const double& GrabFinalAlpha() const{ return finalAlpha; }
    const double& GrabAlphaFalloff() const{ return alphaFalloff; }
    const double& GrabFinalDisplacement() const{ return smallestTrialInfNorm; }
    const double GrabEnergyDifference() const{ return Einit - Efinal; }
    const double& GrabEinit() const{ return Einit; }
    const double& GrabEfinal() const{ return Efinal; }
    const std::vector<double>& GrabSearchedEnergies() const{ return searchedEnergies; }

    void PrintInfo() const {
        if(!success){
            std::cout << "[LineSearch::Info] [DEBUG] line search iterations=" << iterationsDone << ", alphaFalloff=" << alphaFalloff << ", finalAlpha=" << finalAlpha << std::endl;
            std::cout << "[LineSearch::Info] [DEBUG] energy (X)=" << GrabEinit() << std::endl;
            for(int i = 0; i < searchedEnergies.size(); i++){
                std::cout << "[LineSearch::Info] [DEBUG] trial position=" << i << ", E=" << searchedEnergies[i] << ", gain=" << (GrabEinit() - searchedEnergies[i]) << std::endl;
            }
            std::cout << "[LineSearch::Info] [DEBUG] final step (inf-norm)=" << GrabFinalDisplacement() << std::endl;

            
            if(searchedEnergies.size() > 0){
                // this means the energy decreases as alpha vanishes, so dx is an ascent direction
                bool monotonDecrease = true;

                double prev = searchedEnergies[0];

                for(int i = 1; i < searchedEnergies.size(); i++){
                    double next = searchedEnergies[i];

                    if(next > prev){
                        monotonDecrease = false;
                        break;
                    }
                }

                if(monotonDecrease){
                    std::cout << "[LineSearch::Info] [WARN] Energy monotonically decreases towards X along DX" << std::endl;
                }
            }

        }else if(iterationsDone > 0){
            std::cout << "[LineSearch::Info] [Success] iterations=" << iterationsDone<< ", energy_difference=" << GrabEnergyDifference() << ", Einit=" << GrabEinit() << ", Efinal=" << GrabEfinal() << std::endl;
        }
     
        
    }

private:
    int iterationsDone;
    bool success;
    double alphaFalloff;
    double finalAlpha;
    double smallestTrialInfNorm;
    double Einit;
    double Efinal;
    std::vector<double> searchedEnergies;

};

class LineSearch : public IpcModule{
public:
    LineSearch(IpcSolver* baseSolver);

    [[nodiscard]]
    LineSearchEvaluation Search(const std::string& X, const std::string& DX, const std::string& GRADIENT, double alphaFalloff,
                const SimulationSettings& stepSettings, PotentialBuilder* potentialBuilder, bool doLineSearch = true);

    void ScaleDX(const std::string& DX, double alpha);

public:
    const std::string& GrabTrialDX () const { return TRIAL_DX; }
    const std::string& GrabTrialX () const { return TRIAL_X; }
public:
    static constexpr double kMinimumDxLength = 1e-10;
    static constexpr double kC1 = 1e-4;

private:
    std::string TRIAL_DX = "lineSearchTrialDX";
    std::string TRIAL_X = "lineSearchTrialX";
};