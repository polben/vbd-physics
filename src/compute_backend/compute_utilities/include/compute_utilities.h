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

    if(numElements <= 0){
        std::cerr << "Cant reduce 0 elements" << std::endl;
        return -1.0;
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

    int pass = 0;
    int elementsPerThread = 256;
    int elementsToReduce = numElements;

    std::string ping = UTIL_DOUBLE1_BUFFER_1;
    std::string pong = UTIL_DOUBLE1_BUFFER_2;

    do
    {
        int threadsToDispatch = (elementsToReduce + elementsPerThread - 1) / elementsPerThread;
        
        DispatchConfig reductionConfig(threadsToDispatch);

        reductionConfig.Buffer(IN_DOUBLE3_BUFFER);
        reductionConfig.Buffer(ping);
        reductionConfig.Buffer(pong);

        reductionConfig.Uniform("elementsToReduce", elementsToReduce);
        reductionConfig.Uniform("elementsPerThread", elementsPerThread);
        reductionConfig.Uniform("passNumber", pass);

        dispatcher->Dispatch("max_lengthsq_reduction.comp", reductionConfig);

        std::swap(ping, pong);

        elementsToReduce = threadsToDispatch;

        pass++;
    }while(elementsToReduce > 1);

    std::string resultBuffer;

    if(pass % 2 == 0){ // result in UTIL_DOUBLE1_BUFFER_1
        resultBuffer = UTIL_DOUBLE1_BUFFER_1;
    }else{
        resultBuffer = UTIL_DOUBLE1_BUFFER_2;
    }

    double maxLengthSquared = 0.0;

    GLuint resultBufferId = 0;

    if (!bufferManager->getBufferId(resultBuffer, resultBufferId))
    {
        std::cerr << resultBuffer
                  << " does not exist."
                  << std::endl;

        return -1.0;
    }

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        resultBufferId);

    glGetBufferSubData(
        GL_SHADER_STORAGE_BUFFER,
        0,
        sizeof(double),
        &maxLengthSquared);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

    return maxLengthSquared;
}

static double Double3Dot(
    ComputeDispatcher* dispatcher,
    int numElements,
    const std::string& IN_DOUBLE3_VEC1,
    const std::string& IN_DOUBLE3_VEC2)
{
    if(numElements <= 0){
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

    int pass = 0;
    int elementsPerThread = 256;
    int elementsToReduce = numElements;

    std::string ping = UTIL_DOUBLE1_BUFFER_1;
    std::string pong = UTIL_DOUBLE1_BUFFER_2;

    do
    {
        int threadsToDispatch = (elementsToReduce + elementsPerThread - 1) / elementsPerThread;
        
        DispatchConfig reductionConfig(threadsToDispatch);

        reductionConfig.Buffer(IN_DOUBLE3_VEC1);
        reductionConfig.Buffer(IN_DOUBLE3_VEC2);
        reductionConfig.Buffer(ping);
        reductionConfig.Buffer(pong);

        reductionConfig.Uniform("elementsToReduce", elementsToReduce);
        reductionConfig.Uniform("elementsPerThread", elementsPerThread);
        reductionConfig.Uniform("passNumber", pass);

        dispatcher->Dispatch("dot_reduction.comp", reductionConfig);

        std::swap(ping, pong);

        elementsToReduce = threadsToDispatch;

        pass++;
    }while(elementsToReduce > 1);


    std::string resultBuffer;

    if(pass % 2 == 0){ // result in UTIL_DOUBLE1_BUFFER_1
        resultBuffer = UTIL_DOUBLE1_BUFFER_1;
    }else{
        resultBuffer = UTIL_DOUBLE1_BUFFER_2;
    }

    double dotProduct = 0.0;

    GLuint resultBufferId = 0;

    if (!bufferManager->getBufferId(resultBuffer, resultBufferId))
    {
        std::cerr << resultBuffer
                  << " does not exist."
                  << std::endl;

        return 0.0;
    }

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        resultBufferId);

    glGetBufferSubData(
        GL_SHADER_STORAGE_BUFFER,
        0,
        sizeof(double),
        &dotProduct);

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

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
