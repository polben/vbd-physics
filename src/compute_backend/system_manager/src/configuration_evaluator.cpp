#include "configuration_evaluator.h"
#include <limits>


ConfigurationEvaluator::ConfigurationEvaluator(){

}

void ConfigurationEvaluator::DebugConfiguration(const SystemConfiguration& configuration){

    constexpr double kDoublePrecision = 1e-8;
    std::cerr << "ConfigurationEvaluator: kDoublePrecision=" << kDoublePrecision << std::endl;

    double minDist = 99999;
    int numParticlesClose = 0;

    for(const auto& spring : configuration.GrabSprings()){
        dvec3 s0 = configuration.GrabNodes()[spring.a];
        dvec3 s1 = configuration.GrabNodes()[spring.b];

        auto d = length(s0 - s1);
        if(d < minDist){
            minDist = d;
        }

        if(d <= kDoublePrecision){
            numParticlesClose++;
        }
    }

    std::cerr << "ConfigurationEvaluator: Particle min distance=" << minDist << std::endl;
    std::cerr << "ConfigurationEvaluator: particles close=" << numParticlesClose << std::endl;

    double minStretch = std::numeric_limits<double>::max();
    double maxStretch = std::numeric_limits<double>::min();
    int numSpringsRest = 0;

    for(const auto& spring : configuration.GrabSprings()){
        dvec3 s0 = configuration.GrabNodes()[spring.a];
        dvec3 s1 = configuration.GrabNodes()[spring.b];

        auto d = length(s0 - s1);
        auto stretch = std::abs(d - spring.dist);

        minStretch = std::min(minStretch, stretch);
        maxStretch = std::max(maxStretch, stretch);

        if(stretch <= kDoublePrecision){
            numSpringsRest++;
        }
    }

    std::cerr << "ConfigurationEvaluator: min spring stretch=" << minStretch << std::endl;
    std::cerr << "ConfigurationEvaluator: max spring stretch=" << maxStretch << std::endl;
    std::cerr << "ConfigurationEvaluator: springs rest=" << numSpringsRest << std::endl;

}
