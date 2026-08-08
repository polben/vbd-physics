#pragma once

#include "compute_dispatcher.h"
#include "dispatch_config.h"
#include <string>

namespace Paralell {

    static void Add(const std::string& source, const std::string& target, int numElements, std::unique_ptr<ComputeDispatcher>& dispatcher){
        DispatchConfig config(numElements);
  
        config.Buffer(source);
        config.Buffer(target);

        config.Uniform("maxElements", numElements);
        
        dispatcher->Dispatch("component_add.comp", config);
    }

    static void Add(const std::string& target, float3 value, int numElements, std::unique_ptr<ComputeDispatcher>& dispatcher){
        DispatchConfig config(numElements);
  
        config.Buffer(target);

        config.Uniform("maxElements", numElements);
        config.Uniform("valueAdd", value);
        
        dispatcher->Dispatch("scalar_add.comp", config);
    }

    static void Multiply(const std::string& target, float value, int numElements, std::unique_ptr<ComputeDispatcher>& dispatcher){
        DispatchConfig config(numElements);
  
        config.Buffer(target);

        config.Uniform("maxElements", numElements);
        config.Uniform("valueMultiply", value);
        
        dispatcher->Dispatch("scalar_multiply.comp", config);
    }

    static void Multiply(
        const std::string& source,
        const std::string& target,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(numElements);

        config.Buffer(source);
        config.Buffer(target);

        config.Uniform("maxElements", numElements);

        dispatcher->Dispatch("component_multiply.comp", config);
    }
    
    static void Subtract(
        const std::string& source,
        const std::string& target,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(numElements);

        config.Buffer(source);
        config.Buffer(target);

        config.Uniform("maxElements", numElements);

        dispatcher->Dispatch("component_subtract.comp", config);
    }

    static void Subtract(
        const std::string& target,
        float3 value,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(numElements);

        config.Buffer(target);

        config.Uniform("maxElements", numElements);
        config.Uniform("valueSubtract", value);

        dispatcher->Dispatch("scalar_subtract.comp", config);
    }

    static void SetValue(
        const std::string& target,
        float3 value,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(numElements);

        config.Buffer(target);

        config.Uniform("maxElements", numElements);
        config.Uniform("value", value);

        dispatcher->Dispatch("set_value.comp", config);
    }

    static void Copy(
        const std::string& source,
        const std::string& target,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(numElements);

        config.Buffer(source);
        config.Buffer(target);

        config.Uniform("maxElements", numElements);

        dispatcher->Dispatch("copy.comp", config);
    }
}