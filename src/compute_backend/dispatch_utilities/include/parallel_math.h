#pragma once

#include "compute_dispatcher.h"
#include "dispatch_config.h"
#include <string>
#include "compute_buffer_manager.h"

namespace Parallel {

    static void Add(
        const std::string& source,
        const std::string& target,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(numElements);

        config.Buffer(source);
        config.Buffer(target);

        config.Uniform("maxElements", numElements);

        dispatcher->Dispatch("component_add.comp", config);
    }


    static void Add(
        const std::string& target,
        double3 value,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(numElements);

        config.Buffer(target);

        config.Uniform("maxElements", numElements);
        config.Uniform("valueAdd", value);

        dispatcher->Dispatch("scalar_add.comp", config);
    }


    static void Multiply(
        const std::string& target,
        double value,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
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
        double3 value,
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
        double3 value,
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


    static double MaxLength(
        const std::string& values,
        const std::string& maximum,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(64);

        config.Buffer(values);
        config.Buffer(maximum);

        config.Uniform("maxElements", numElements);

        dispatcher->Dispatch("max_length.comp", config);

        ComputeBufferManager* bufferManagerDispatcher =
            dispatcher->GetBufferManager();

        GLuint maximumBufferId = 0;

        if (!bufferManagerDispatcher->getBufferId(maximum, maximumBufferId))
        {
            std::cerr << maximum << " does not exist." << std::endl;
            return 0.0;
        }

        double result = 0.0;

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, maximumBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            sizeof(double),
            &result
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        return result;
    }


    static double Min(
        const std::string& values,
        const std::string& minimumResult,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(64);

        config.Buffer(values);
        config.Buffer(minimumResult);

        config.Uniform("maxElements", numElements);

        dispatcher->Dispatch("scalar_min.comp", config);

        ComputeBufferManager* bufferManagerDispatcher =
            dispatcher->GetBufferManager();

        GLuint minimumResultBufferId = 0;

        if (!bufferManagerDispatcher->getBufferId(minimumResult, minimumResultBufferId))
        {
            std::cerr << minimumResult << " does not exist." << std::endl;
            return 0.0;
        }

        double result = 0.0;

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, minimumResultBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            sizeof(double),
            &result
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        return result;
    }


    static double SumLength(
        const std::string& values,
        const std::string& sum,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(64);

        config.Buffer(values);
        config.Buffer(sum);

        config.Uniform("maxElements", numElements);

        dispatcher->Dispatch("sum_length.comp", config);

        ComputeBufferManager* bufferManagerDispatcher =
            dispatcher->GetBufferManager();

        GLuint sumBufferId = 0;

        if (!bufferManagerDispatcher->getBufferId(sum, sumBufferId))
        {
            std::cerr << sum << " does not exist." << std::endl;
            return 0.0;
        }

        double result = 0.0;

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, sumBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            sizeof(double),
            &result
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        return result;
    }


    static double Dot(
        const std::string& vector1,
        const std::string& vector2,
        const std::string& result,
        int numElements,
        std::unique_ptr<ComputeDispatcher>& dispatcher)
    {
        DispatchConfig config(64);

        config.Buffer(vector1);
        config.Buffer(vector2);
        config.Buffer(result);

        config.Uniform("maxElements", numElements);

        dispatcher->Dispatch("dot.comp", config);

        ComputeBufferManager* bufferManagerDispatcher =
            dispatcher->GetBufferManager();

        GLuint resultBufferId = 0;

        if (!bufferManagerDispatcher->getBufferId(result, resultBufferId))
        {
            std::cerr << result << " does not exist." << std::endl;
            return 0.0;
        }

        double dotProduct = 0.0;

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, resultBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            sizeof(double),
            &dotProduct
        );

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        return dotProduct;
    }
}