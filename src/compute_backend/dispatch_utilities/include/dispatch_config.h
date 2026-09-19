#pragma once

#include "double_math.h"
#include "scalars_math.h"
#include <string>
#include <string_view>
#include <vector>

enum UniformType{
    INT = 0,
    UINT = 1,
    FLOAT = 2,
    FLOAT3 = 3,
    DOUBLE = 4,
    DOUBLE3 = 5,
    DVEC3 = 6,
};

class ComputeUniform{
public:
    ComputeUniform(std::string name, int value){
        this->intValue = value;
        this->name = name;
        this->type = UniformType::INT;
    }

    ComputeUniform(std::string name, float value){
        this->floatValue = value;
        this->name = name;
        this->type = UniformType::FLOAT;
    }

    ComputeUniform(std::string name, float3 value){
        this->float3Value = value;
        this->name = name;
        this->type = UniformType::FLOAT3;
    }

    ComputeUniform(std::string name, double value){
        this->doubleValue = value;
        this->name = name;
        this->type = UniformType::DOUBLE;
    }

    ComputeUniform(std::string name, double3 value){
        this->double3Value = value;
        this->name = name;
        this->type = UniformType::DOUBLE3;
    }

    ComputeUniform(std::string name, unsigned int value){
        this->uIntValue = value;
        this->name = name;
        this->type = UniformType::UINT;
    }

    ComputeUniform(std::string name, dvec3 value){
        this->dvec3Value = value;
        this->name = name;
        this->type = UniformType::DVEC3;
    }

    UniformType GetType() const{
        return type;
    }
    
public:
    std::string name;
    int intValue;
    unsigned int uIntValue;
    float floatValue;
    float3 float3Value;
    double doubleValue;
    double3 double3Value;
    dvec3 dvec3Value;

private:
    UniformType type;
};


class DispatchConfig{

public:
    DispatchConfig(int numThreads){
        this->numThreads = numThreads;
    }

    void Buffer(const std::string& bufferName){
        bufferNames.push_back(bufferName);
    }

    void Buffer(const std::string_view& bufferName){
        bufferNames.push_back(std::string(bufferName));
    }

    template<typename type>
    void Uniform(const std::string& name, type t){
        uniforms.push_back(ComputeUniform(name, t));
    }

    template<typename type>
    void Uniform(const char* name, type t){
        uniforms.push_back(ComputeUniform(std::string(name), t));
    }

    void Clear(int newNumThreads){
        bufferNames.clear();
        uniforms.clear();
        numThreads = newNumThreads;
    }
    
    std::vector<std::string> bufferNames;
    std::vector<ComputeUniform> uniforms;
    int numThreads;

};