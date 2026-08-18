#pragma once

#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"

#include <string>
#include <vector>
class ComputeUtilities{

    inline static std::string UTIL_DOUBLE1_BUFFER_1 = "double1_1";
    inline static std::string UTIL_DOUBLE1_BUFFER_2 = "double1_2";

public:

static double Double3MaxLengthSquared(
    ComputeDispatcher* dispatcher,
    int numElements,
    const std::string& IN_DOUBLE3_BUFFER)
{

    if (numElements <= 0)
    {
        std::cerr << "Cant reduce 0 elements" << std::endl;
        return 0.0;
    }

    ComputeBufferManager* bufferManager = dispatcher->GetBufferManager();

    ensureBuffer<double>(
        UTIL_DOUBLE1_BUFFER_1,
        numElements,
        bufferManager);

    ensureBuffer<double>(
        UTIL_DOUBLE1_BUFFER_2,
        numElements,
        bufferManager);

    // Benchmark 4/8/16 on your target hardware.
    constexpr int ELEMENTS_PER_THREAD = 4;

    std::string ping = UTIL_DOUBLE1_BUFFER_1;
    std::string pong = UTIL_DOUBLE1_BUFFER_2;

    int elementsToReduce = numElements;
    int passNumber = 0;

    while (elementsToReduce > 1)
    {

        int threadsNeeded =
            (elementsToReduce + ELEMENTS_PER_THREAD - 1)
            / ELEMENTS_PER_THREAD;

        DispatchConfig reductionConfig(threadsNeeded);

        reductionConfig.Buffer(IN_DOUBLE3_BUFFER);
        reductionConfig.Buffer(ping);
        reductionConfig.Buffer(pong);

        reductionConfig.Uniform(
            "elementsToReduce",
            elementsToReduce);

        reductionConfig.Uniform(
            "elementsPerThread",
            ELEMENTS_PER_THREAD);

        reductionConfig.Uniform(
            "passNumber",
            passNumber);
        
        int dispatchedNum = 0;

        dispatcher->Dispatch(
            "max_lensq_tree.comp",
            reductionConfig, nullptr, &dispatchedNum);

        // The output becomes the input of the next pass.
        std::swap(ping, pong);

        elementsToReduce = dispatchedNum;
        ++passNumber;
    }

    // If the original input was <= 1 element, there was no dispatch.
    // In that case the result isn't in ping/pong yet.
    //
    // For the normal reduction path, ping contains the final result.
    if (numElements == 1)
    {
        GLuint inputBufferId = 0;

        if (!bufferManager->getBufferId(
                IN_DOUBLE3_BUFFER,
                inputBufferId))
        {
            std::cerr << IN_DOUBLE3_BUFFER
                      << " does not exist."
                      << std::endl;

            return 0.0;
        }

        // We could either dispatch a special case or simply calculate
        // the one-element dot product on the CPU.
        //
        // Since this case is normally irrelevant for a GPU reduction,
        // do it here.
        //
        // This assumes your input buffer is laid out as your double3
        // structure above.
        double3 v1{};

        glBindBuffer(
            GL_SHADER_STORAGE_BUFFER,
            inputBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            sizeof(double3),
            &v1);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);


        return
            v1.x * v1.x +
            v1.y * v1.y +
            v1.z * v1.z;
    }

    // ping was swapped after every pass, so it contains the final
    // reduction result.
    const std::string& resultBuffer = ping;

    GLuint resultBufferId = 0;

    if (!bufferManager->getBufferId(
            resultBuffer,
            resultBufferId))
    {
        std::cerr << resultBuffer
                  << " does not exist."
                  << std::endl;

        return 0.0;
    }

    double dotProduct = 0.0;

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        resultBufferId);

    glGetBufferSubData(
        GL_SHADER_STORAGE_BUFFER,
        0,
        sizeof(double),
        &dotProduct);

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        0);

    return dotProduct;
}


static double Double3Dot(
    ComputeDispatcher* dispatcher,
    int numElements,
    const std::string& IN_DOUBLE3_VEC1,
    const std::string& IN_DOUBLE3_VEC2)
{
    if (numElements <= 0)
    {
        std::cerr << "Cant reduce 0 elements" << std::endl;
        return 0.0;
    }

    ComputeBufferManager* bufferManager = dispatcher->GetBufferManager();

    ensureBuffer<double>(
        UTIL_DOUBLE1_BUFFER_1,
        numElements,
        bufferManager);

    ensureBuffer<double>(
        UTIL_DOUBLE1_BUFFER_2,
        numElements,
        bufferManager);

    // Benchmark 4/8/16 on your target hardware.
    constexpr int ELEMENTS_PER_THREAD = 4;

    std::string ping = UTIL_DOUBLE1_BUFFER_1;
    std::string pong = UTIL_DOUBLE1_BUFFER_2;

    int elementsToReduce = numElements;
    int passNumber = 0;

    while (elementsToReduce > 1)
    {

        int threadsNeeded =
            (elementsToReduce + ELEMENTS_PER_THREAD - 1)
            / ELEMENTS_PER_THREAD;

        DispatchConfig reductionConfig(threadsNeeded);

        reductionConfig.Buffer(IN_DOUBLE3_VEC1);
        reductionConfig.Buffer(IN_DOUBLE3_VEC2);
        reductionConfig.Buffer(ping);
        reductionConfig.Buffer(pong);

        reductionConfig.Uniform(
            "elementsToReduce",
            elementsToReduce);

        reductionConfig.Uniform(
            "elementsPerThread",
            ELEMENTS_PER_THREAD);

        reductionConfig.Uniform(
            "passNumber",
            passNumber);
        
        int dispatchedNum = 0;

        dispatcher->Dispatch(
            "dot_reduction_tree.comp",
            reductionConfig, nullptr, &dispatchedNum);

        // The output becomes the input of the next pass.
        std::swap(ping, pong);

        elementsToReduce = dispatchedNum;
        ++passNumber;
    }

    // If the original input was <= 1 element, there was no dispatch.
    // In that case the result isn't in ping/pong yet.
    //
    // For the normal reduction path, ping contains the final result.
    if (numElements == 1)
    {
        GLuint inputBufferId = 0;

        if (!bufferManager->getBufferId(
                IN_DOUBLE3_VEC1,
                inputBufferId))
        {
            std::cerr << IN_DOUBLE3_VEC1
                      << " does not exist."
                      << std::endl;

            return 0.0;
        }

        // We could either dispatch a special case or simply calculate
        // the one-element dot product on the CPU.
        //
        // Since this case is normally irrelevant for a GPU reduction,
        // do it here.
        //
        // This assumes your input buffer is laid out as your double3
        // structure above.
        double3 v1{};
        double3 v2{};

        glBindBuffer(
            GL_SHADER_STORAGE_BUFFER,
            inputBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            sizeof(double3),
            &v1);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        GLuint inputBufferId2 = 0;

        if (!bufferManager->getBufferId(
                IN_DOUBLE3_VEC2,
                inputBufferId2))
        {
            std::cerr << IN_DOUBLE3_VEC2
                      << " does not exist."
                      << std::endl;

            return 0.0;
        }

        glBindBuffer(
            GL_SHADER_STORAGE_BUFFER,
            inputBufferId2);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            sizeof(double3),
            &v2);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        return
            v1.x * v2.x +
            v1.y * v2.y +
            v1.z * v2.z;
    }

    // ping was swapped after every pass, so it contains the final
    // reduction result.
    const std::string& resultBuffer = ping;

    GLuint resultBufferId = 0;

    if (!bufferManager->getBufferId(
            resultBuffer,
            resultBufferId))
    {
        std::cerr << resultBuffer
                  << " does not exist."
                  << std::endl;

        return 0.0;
    }

    double dotProduct = 0.0;

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        resultBufferId);

    glGetBufferSubData(
        GL_SHADER_STORAGE_BUFFER,
        0,
        sizeof(double),
        &dotProduct);

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        0);

    return dotProduct;
}

private:

    template<typename T>
    static void ensureBuffer(const std::string& requiredBufferName, int requiredNumElements, ComputeBufferManager* bufferManager){
        if(!bufferManager->hasBuffer(requiredBufferName)){
            bufferManager->addBuffer(requiredBufferName);
        }

        int numElementsHelper = bufferManager->NumElements(requiredBufferName);

        if(requiredNumElements > numElementsHelper){
            bufferManager->AppendData(requiredBufferName, std::vector<T>(requiredNumElements - numElementsHelper));
        }
    }

};
