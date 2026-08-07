#pragma once

#include "scalars_math.h"
#include <string>
#include <string_view>
#include <vector>

enum UniformType{
    INT = 0,
    FLOAT = 1,
    FLOAT3 = 2,
};

class Uniform{
public:
    Uniform(std::string name, int value){
        this->intValue = value;
        this->name = name;
        this->type = UniformType::INT;
    }

    Uniform(std::string name, float value){
        this->floatValue = value;
        this->name = name;
        this->type = UniformType::FLOAT;
    }

    Uniform(std::string name, float3 value){
        this->float3Value = value;
        this->name = name;
        this->type = UniformType::FLOAT3;
    }

    UniformType GetType() const{
        return type;
    }
    
public:
    std::string name;
    int intValue;
    float floatValue;
    float3 float3Value;

private:
    UniformType type;
};


class ComputeOperand{

public:
    ComputeOperand(int numThreads){
        this->numThreads = numThreads;
    }

    void AddBuffer(const std::string& bufferName){
        bufferNames.push_back(bufferName);
    }

    void AddBuffer(const std::string_view& bufferName){
        bufferNames.push_back(std::string(bufferName));
    }

    void AddUniform(const Uniform& uniform){
        uniforms.push_back(uniform);
    }

    std::vector<std::string> bufferNames;
    std::vector<Uniform> uniforms;
    int numThreads;

};