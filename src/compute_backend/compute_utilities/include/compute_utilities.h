#pragma once

#include "bvh_builder.h"
#include "activate_context.h"
#include "compute_buffer_manager.h"
#include "compute_dispatcher.h"
#include "dispatch_config.h"
#include "double_math.h"
#include "logging.h"
#include "scalars_math.h"
#include "sparse_matrix_vector.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <string>
#include <utility>
#include <vector>
class ComputeUtilities{

    inline static std::string UTIL_DOUBLE1_BUFFER_1 = "double1_1";
    inline static std::string UTIL_DOUBLE1_BUFFER_2 = "double1_2";
    inline static std::string UTIL_DAABB_BUFFER_1 = "daabb_1";
    inline static std::string UTIL_DAABB_BUFFER_2 = "daabb_2";

    inline static std::string UTIL_BUCKETS1 = "buckets1";
    inline static std::string UTIL_BUCKETS2 = "buckets2";
    inline static std::string UTIL_KEYS = "util_keys1";
    inline static std::string UTIL_VALUES = "util_keys2";

    inline static std::string UTIL_PREFIX_1 = "utilPrefixBuffer1";

    inline static std::string UTIL_RANK_1 = "ranksBuffer";

    inline static const std::string kDOUBLE_REDUCTION_BUFFER = "computeUtilsDoubleReductionBuffer";


public:

#include <vector>
#include <algorithm>
#include <numeric>
#include <string>

static void RangeContractionCPU(
    const std::vector<unsigned int>& keys,
    std::vector<range>& outRanges,
    std::vector<unsigned int>& outPermutation
) {
    const size_t numKeys = keys.size();

    outRanges.clear();
    outPermutation.resize(numKeys);

    if (numKeys == 0) {
        return;
    }

    // Initialize permutation with original input indices.
    std::iota(
        outPermutation.begin(),
        outPermutation.end(),
        0u
    );

    // Stable sort indices based on their corresponding keys.
    std::stable_sort(
        outPermutation.begin(),
        outPermutation.end(),
        [&keys](unsigned int a, unsigned int b) {
            return keys[a] < keys[b];
        }
    );

    // Construct ranges of consecutive equal keys.
    unsigned int rangeStart = 0;
    unsigned int currentKey = keys[outPermutation[0]];

    for (unsigned int i = 1; i < numKeys; ++i) {
        unsigned int key = keys[outPermutation[i]];

        if (key != currentKey) {
            outRanges.push_back({
                currentKey,
                rangeStart,
                i
            });

            currentKey = key;
            rangeStart = i;
        }
    }

    // Append the final range.
    outRanges.push_back({
        currentKey,
        rangeStart,
        static_cast<unsigned int>(numKeys)
    });
}


static void RangeContraction(const std::string& SORT_KEYS, const std::string& OUT_RANGES, const std::string& OUT_PERMUTATION, int* OUT_NUM_RANGES, ComputeDispatcher* dispatcher,
    // note: todo: if you read this make sure to copy it immediately
    std::string* OUT_RANGE_FLAGS = nullptr, // otherwise it will update on the next range contraction call
    std::string* OUT_RANGE_FLAG_PREFIXES = nullptr,
    std::string* OUT_RANGE_STARTS = nullptr
){

    const auto& bm = dispatcher->GetBufferManager();

    int numKeys = bm->NumElements(SORT_KEYS);

    ComputeUtilities::ensureBuffer<unsigned int>(OUT_PERMUTATION, numKeys, bm);
    ComputeUtilities::IndexBuffer(OUT_PERMUTATION, dispatcher);

    std::string nonConstKeysApiComp = SORT_KEYS;
    std::string nonConstPermuationApiComp = OUT_PERMUTATION;
    ComputeUtilities::Radix(nonConstKeysApiComp, nonConstPermuationApiComp, dispatcher, numKeys);

    std::string RANGE_FLAGS = "rangeContractionRangeFlags";
    if(OUT_RANGE_FLAGS){
        *OUT_RANGE_FLAGS = RANGE_FLAGS;
    }

    ComputeUtilities::ensureBuffer<unsigned int>(RANGE_FLAGS, numKeys, bm);

    DispatchConfig rangeFlagConfig(numKeys);
    rangeFlagConfig.Buffer(SORT_KEYS);
    rangeFlagConfig.Buffer(RANGE_FLAGS);
    rangeFlagConfig.Uniform("numElements", (unsigned int)numKeys);
    dispatcher->Dispatch("determine_range_flags.comp", rangeFlagConfig);

    std::string RANGE_FLAG_PREFIXES = "rangeContractionFlagPrefixBuffer";
    if(OUT_RANGE_FLAG_PREFIXES){
        *OUT_RANGE_FLAG_PREFIXES = RANGE_FLAG_PREFIXES;
    }

    ComputeUtilities::ensureBuffer<unsigned int>(RANGE_FLAG_PREFIXES, numKeys, bm);

    ComputeUtilities::PrefixScan(RANGE_FLAGS, RANGE_FLAG_PREFIXES, numKeys, 1, dispatcher);

    int numRanges = 0;

    if (numKeys > 0)
    {
        unsigned int lastPrefix = ComputeUtilities::ReadValueAt<unsigned int>(
            numKeys - 1,
            RANGE_FLAG_PREFIXES,
            bm
        );

        unsigned int lastFlag = ComputeUtilities::ReadValueAt<unsigned int>(
            numKeys - 1,
            RANGE_FLAGS,
            bm
        );

        numRanges = static_cast<int>(lastPrefix + lastFlag);
    }

    if(numRanges <= 0){
        LOG_ERROR() << "Invalid parameters in range contraction";
        return;
    }

    if(OUT_NUM_RANGES){
        *OUT_NUM_RANGES = numRanges;
    }

    std::string RANGE_STARTS = "rangeContractionRangeStarts";
    if(OUT_RANGE_STARTS){
        *OUT_RANGE_STARTS = RANGE_STARTS;
    }

    ComputeUtilities::ensureBuffer<unsigned int>(RANGE_STARTS, numRanges, bm);

    DispatchConfig scatterRowStartsConfig(numKeys);
    scatterRowStartsConfig.Buffer(RANGE_FLAGS);
    scatterRowStartsConfig.Buffer(RANGE_FLAG_PREFIXES);
    scatterRowStartsConfig.Buffer(RANGE_STARTS);
    scatterRowStartsConfig.Uniform("numKeys", (unsigned int)numKeys);
    dispatcher->Dispatch("scatter_ranges.comp", scatterRowStartsConfig);

    // note: use the input buffer, dont hardcode range buffer

    // construct row ranges
    // (0,0,3), (2,3,4), (3,4,5), (9,5,...), ... 
    ComputeUtilities::ensureBuffer<range>(OUT_RANGES, numRanges, bm);

    DispatchConfig constructRangeConfig(numRanges);
    constructRangeConfig.Buffer(RANGE_STARTS);
    constructRangeConfig.Buffer(SORT_KEYS);
    constructRangeConfig.Buffer(OUT_RANGES);
    constructRangeConfig.Uniform("numKeys", (unsigned int)numKeys);
    constructRangeConfig.Uniform("numRanges", (unsigned int)numRanges);
    dispatcher->Dispatch("construct_ranges.comp", constructRangeConfig);

}

template<typename T>
[[nodiscard]]
static T ReadValueAt(int index, const std::string& BUFFER, ComputeBufferManager* bm)
{
    ActivateContext active(bm->GetOwningContext());

    GLuint inputBufferId = 0;

    if (!bm->getBufferId(BUFFER, inputBufferId))
    {
        std::cerr << "[ReadValueAt] " << BUFFER << " does not exist." << std::endl;
        return {};
    }

    T value{};

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, inputBufferId);

    glGetBufferSubData(
        GL_SHADER_STORAGE_BUFFER,
        static_cast<GLintptr>(index * sizeof(T)),
        sizeof(T),
        &value
    );

    glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

    return value;
}


static void MultiplyDvec3(
    const std::string& SRC_DVEC3,
    double alpha,
    ComputeDispatcher* dispatcher
){
    int numElementsSrc = dispatcher->GetBufferManager()->NumElements(SRC_DVEC3);

    DispatchConfig multiplyDvec3Config(numElementsSrc);
    multiplyDvec3Config.Buffer(SRC_DVEC3);
    multiplyDvec3Config.Uniform("numElements", (unsigned int)numElementsSrc);
    multiplyDvec3Config.Uniform("alpha", (double)alpha);
    dispatcher->Dispatch("dvec3_multiply.comp", multiplyDvec3Config);
}

static void IndexBuffer(
    const std::string& DST_UINT,
    ComputeDispatcher* dispatcher
){
    int numElementsDst = dispatcher->GetBufferManager()->NumElements(DST_UINT);

    DispatchConfig indexBufferConfig(numElementsDst);
    indexBufferConfig.Buffer(DST_UINT);
    indexBufferConfig.Uniform("numElements", (unsigned int)numElementsDst);
    dispatcher->Dispatch("index_buffer_uint.comp", indexBufferConfig);
}

static void CopyDvec3(
    const std::string& SRC_DVEC3,
    const std::string& DST_DVEC3,
    ComputeDispatcher* dispatcher
){
    int numElementsSrc = dispatcher->GetBufferManager()->NumElements(SRC_DVEC3);
    int numElementsDst = dispatcher->GetBufferManager()->NumElements(DST_DVEC3);

    if(numElementsDst != numElementsSrc){
        std::cerr << "ComputeUtilities::CopyDvec3 invalid arguments" << std::endl;
        return;
    }

    DispatchConfig copyDvec3Config(numElementsSrc);
    copyDvec3Config.Buffer(SRC_DVEC3);
    copyDvec3Config.Buffer(DST_DVEC3);
    copyDvec3Config.Uniform("numElements", (unsigned int)numElementsSrc);
    dispatcher->Dispatch("copy_dvec3.comp", copyDvec3Config);

}

static void CopyDouble(
    const std::string& SRC_DVEC,
    const std::string& DST_DVEC,
    ComputeDispatcher* dispatcher
){
    int numElementsSrc = dispatcher->GetBufferManager()->NumElements(SRC_DVEC);
    int numElementsDst = dispatcher->GetBufferManager()->NumElements(DST_DVEC);

    if(numElementsDst != numElementsSrc){
        std::cerr << "ComputeUtilities::CopyDouble invalid arguments" << std::endl;
        return;
    }

    DispatchConfig copyDoubleConfig(numElementsSrc);
    copyDoubleConfig.Buffer(SRC_DVEC);
    copyDoubleConfig.Buffer(DST_DVEC);
    copyDoubleConfig.Uniform("numElements", (unsigned int)numElementsSrc);
    dispatcher->Dispatch("copy_double.comp", copyDoubleConfig);
    
}

[[nodiscard]]
static double SumDouble(
    const std::string& DOUBLE_VEC,
    int numElements,
    ComputeDispatcher* dispatcher)
{

    if (numElements <= 0)
    {
        std::cerr << "Cant sum-reduce 0 elements" << std::endl;
        return 0.0;
    }

    if(numElements == 1){
        const double result = ComputeUtilities::ReadValueAt<double>(0, DOUBLE_VEC, dispatcher->GetBufferManager());
        return result;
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
    constexpr int ELEMENTS_PER_THREAD = 1;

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

        reductionConfig.Buffer(DOUBLE_VEC);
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
            "sum_double.comp",
            reductionConfig, nullptr, &dispatchedNum);

        // The output becomes the input of the next pass.
        std::swap(ping, pong);

        elementsToReduce = dispatchedNum;
        ++passNumber;
    }

    const std::string& resultBuffer = ping;

    const double gpuSum = ComputeUtilities::ReadValueAt<double>(0, resultBuffer, dispatcher->GetBufferManager());
    return gpuSum;
}

static void ZeroD3(
    ComputeDispatcher* dispatcher,
    const std::string& DST_D3)
{
    ComputeBufferManager* bm = dispatcher->GetBufferManager();

    int numElements = bm->NumElements(DST_D3);

    if(numElements <= 0){
        std::cerr << "cant zero a zero len buffer\n";
        return;
    }


    DispatchConfig zeroConfig(numElements);
    zeroConfig.Buffer(DST_D3);
    zeroConfig.Uniform("numElements", (unsigned int)numElements);
    dispatcher->Dispatch("zero_d3.comp", zeroConfig);

}

static void SetDvec3Indexed(
    ComputeDispatcher* dispatcher,
    const std::string& DVEC3_DST,
    const std::vector<dvec3> srcData,
    const std::vector<int> dstIndices
){
    if(srcData.size() != dstIndices.size()){
        std::cerr << "SetDataIndexed invalid parameters" << std::endl;
        return;
    }

    const auto& bm = dispatcher->GetBufferManager();

    // todo: add type checking to buffermanager, save inital types, se we can make this tempalte T
    int srcSize = srcData.size();
    int numElementsDst = bm->NumElements(DVEC3_DST);

    std::string TMP_SRC = "setDataIndexedTmpSrc";
    std::string TMP_DST_IDX = "setDataIndexedTmpIdx";

    ComputeUtilities::ensureBuffer<dvec3>(TMP_SRC, srcSize, bm);
    ComputeUtilities::ensureBuffer<int>(TMP_DST_IDX, srcSize, bm);

    bm->setData(TMP_SRC, srcData);
    bm->setData(TMP_DST_IDX, dstIndices);

    // todo: negative indices
    DispatchConfig indexedSetConfig(srcSize);
    indexedSetConfig.Buffer(TMP_SRC);
    indexedSetConfig.Buffer(DVEC3_DST);
    indexedSetConfig.Buffer(TMP_DST_IDX);
    indexedSetConfig.Uniform("numElementsSrc", (unsigned int)srcSize);
    indexedSetConfig.Uniform("numElementsDst", (unsigned int)numElementsDst);
    dispatcher->Dispatch("set_dvec3_indexed.comp", indexedSetConfig);
    
}

static void SetInfoIndexed(
    ComputeDispatcher* dispatcher,
    const std::string& PINFO_DST,
    const std::vector<particleinfo> srcData,
    const std::vector<int> dstIndices
){
    if(srcData.size() != dstIndices.size()){
        std::cerr << "SetDataIndexed invalid parameters" << std::endl;
        return;
    }

    const auto& bm = dispatcher->GetBufferManager();

    // todo: add type checking to buffermanager, save inital types, se we can make this tempalte T
    int srcSize = srcData.size();
    int numElementsDst = bm->NumElements(PINFO_DST);

    std::string TMP_SRC = "setDataIndexedTmpSrc";
    std::string TMP_DST_IDX = "setDataIndexedTmpIdx";

    ComputeUtilities::ensureBuffer<particleinfo>(TMP_SRC, srcSize, bm);
    ComputeUtilities::ensureBuffer<int>(TMP_DST_IDX, srcSize, bm);

    bm->setData(TMP_SRC, srcData);
    bm->setData(TMP_DST_IDX, dstIndices);

    // todo: negative indices
    DispatchConfig indexedSetConfig(srcSize);
    indexedSetConfig.Buffer(TMP_SRC);
    indexedSetConfig.Buffer(PINFO_DST);
    indexedSetConfig.Buffer(TMP_DST_IDX);
    indexedSetConfig.Uniform("numElementsSrc", (unsigned int)srcSize);
    indexedSetConfig.Uniform("numElementsDst", (unsigned int)numElementsDst);
    dispatcher->Dispatch("set_pinfo_indexed.comp", indexedSetConfig);
    
}

static void ZeroDvec3(
    ComputeDispatcher* dispatcher,
    const std::string& VEC)
{
    ComputeBufferManager* bm = dispatcher->GetBufferManager();

    int numElements = bm->NumElements(VEC);

    if(numElements <= 0){
        std::cerr << "cant zero a zero len buffer\n";
        return;
    }


    DispatchConfig zeroConfig(numElements);
    zeroConfig.Buffer(VEC);
    zeroConfig.Uniform("numElements", (unsigned int)numElements);
    dispatcher->Dispatch("zero_dvec3.comp", zeroConfig);

}

static void ZeroDouble(
    ComputeDispatcher* dispatcher,
    const std::string& VEC)
{
    ComputeBufferManager* bm = dispatcher->GetBufferManager();

    int numElements = bm->NumElements(VEC);

    if(numElements <= 0){
        std::cerr << "cant zero a zero len buffer\n";
        return;
    }


    DispatchConfig zeroConfig(numElements);
    zeroConfig.Buffer(VEC);
    zeroConfig.Uniform("numElements", (unsigned int)numElements);
    dispatcher->Dispatch("zero_double.comp", zeroConfig);

}

static void ZeroUint(
    ComputeDispatcher* dispatcher,
    const std::string& DST_UINT)
{
    ComputeBufferManager* bm = dispatcher->GetBufferManager();

    int numElements = bm->NumElements(DST_UINT);

    if(numElements <= 0){
        std::cerr << "cant zero a zero len buffer\n";
        return;
    }


    DispatchConfig zeroConfig(numElements);
    zeroConfig.Buffer(DST_UINT);
    zeroConfig.Uniform("numElements", (unsigned int)numElements);
    dispatcher->Dispatch("lock_reset.comp", zeroConfig);

}

static void AddDvec3(
    ComputeDispatcher* dispatcher,
    const std::string& SRC_D3,
    const std::string& DST_D3)
{
    ComputeBufferManager* bm = dispatcher->GetBufferManager();

    int numElementsSrc = bm->NumElements(SRC_D3);

    if(numElementsSrc <= 0){
        std::cerr << "src is zero length\n";
        return;
    }

    int numElementsDst = bm->NumElements(DST_D3);

    if(numElementsDst <= 0){
        std::cerr << "dst is zero length\n";
        return;
    }

    if(numElementsDst != numElementsSrc){
        std::cerr << "src and dst not equal\n";
        return;
    }


    DispatchConfig addConfig(numElementsDst);
    addConfig.Buffer(SRC_D3);
    addConfig.Buffer(DST_D3);
    addConfig.Uniform("numElements", (unsigned int)numElementsDst);
    dispatcher->Dispatch("add_dvec3.comp", addConfig);
    
}

static double MaxLengthDvec3(
    ComputeDispatcher* dispatcher,
    int numElements,
    const std::string& IN_DVEC3)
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

        reductionConfig.Buffer(IN_DVEC3);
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
            "max_length_dvec3.comp",
            reductionConfig, nullptr, &dispatchedNum);

        // The output becomes the input of the next pass.
        std::swap(ping, pong);

        elementsToReduce = dispatchedNum;
        ++passNumber;
    }

    // important: fails the test if this is not here.
    // this is a static methods, so if you just call it anywhere, you need the reference to the dispatcher
    ActivateContext active(dispatcher->GetBufferManager()->GetOwningContext());


    // If the original input was <= 1 element, there was no dispatch.
    // In that case the result isn't in ping/pong yet.
    //
    // For the normal reduction path, ping contains the final result.
    if (numElements == 1)
    {
        GLuint inputBufferId = 0;

        if (!bufferManager->getBufferId(
                IN_DVEC3,
                inputBufferId))
        {
            std::cerr << IN_DVEC3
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
        dvec3 v1{};

        glBindBuffer(
            GL_SHADER_STORAGE_BUFFER,
            inputBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            sizeof(dvec3),
            &v1);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);


        return std::sqrt(dot(v1, v1));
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

    double maxLength = 0.0;

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        resultBufferId);

    glGetBufferSubData(
        GL_SHADER_STORAGE_BUFFER,
        0,
        sizeof(double),
        &maxLength);

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        0);

    return maxLength;
}

static bool ReduceDoubles2(
    unsigned int numElements,
    const std::string& inputBuffer,
    std::string* resultBuffer,
    ComputeDispatcher* dispatcher,
    unsigned int elementsPerThread = 4)
{
    constexpr unsigned int localSize = 64;

    if (resultBuffer == nullptr || dispatcher == nullptr)
    {
        return false;
    }

    if (numElements == 0 || elementsPerThread == 0)
    {
        std::cerr << "[ComputeUtilities::ReduceDoubles2] "
                  << "Invalid reduction parameters" << std::endl;
        return false;
    }

    if (numElements == 1)
    {
        *resultBuffer = inputBuffer;
        return true;
    }

    ComputeBufferManager* bufferManager =
        dispatcher->GetBufferManager();

    const unsigned int elementsPerGroup =
        localSize * elementsPerThread;

    const unsigned int firstPassOutputCount =
        (numElements + elementsPerGroup - 1) / elementsPerGroup;

    ensureBuffer<double>(
        kDOUBLE_REDUCTION_BUFFER,
        firstPassOutputCount,
        bufferManager);

    std::string ping = inputBuffer;
    std::string pong = kDOUBLE_REDUCTION_BUFFER;

    unsigned int elementsToReduce = numElements;

    while (elementsToReduce > 1)
    {
        const unsigned int invocationsNeeded =
            (elementsToReduce + elementsPerThread - 1)
            / elementsPerThread;

        const unsigned int outputCount =
            (invocationsNeeded + localSize - 1) / localSize;

        DispatchConfig reductionConfig(invocationsNeeded);

        reductionConfig.Buffer(ping);
        reductionConfig.Buffer(pong);

        reductionConfig.Uniform(
            "numElements",
            elementsToReduce);

        reductionConfig.Uniform(
            "elementsPerThread",
            elementsPerThread);

        dispatcher->Dispatch(
            "reduce_doubles2.comp",
            reductionConfig);

        *resultBuffer = pong;

        std::swap(ping, pong);

        elementsToReduce = outputCount;
    }

    return true;
}


static bool ReduceDouble(
    unsigned int numelements,
    const std::string& DOUBLE_BUFFER,
    std::string* RESULT_BUFFER,
    ComputeDispatcher* dispatcher,
    int elementsPerThread = 4
){
    if (numelements <= 0)
    {
        std::cerr << "[ComputeUtilities::DotDouble] Cant reduce 0 elements" << std::endl;
        return false;
    }

    if(numelements == 1){
        *RESULT_BUFFER = DOUBLE_BUFFER;
    }

    ComputeBufferManager* bufferManager = dispatcher->GetBufferManager();

    ensureBuffer<double>(
        kDOUBLE_REDUCTION_BUFFER,
        numelements,
        bufferManager);


    std::string ping = DOUBLE_BUFFER;
    std::string pong = kDOUBLE_REDUCTION_BUFFER;

    int elementsToReduce = numelements;
    int passNumber = 0;

    while (elementsToReduce > 1)
    {

        int threadsNeeded =
            (elementsToReduce + elementsPerThread - 1)
            / elementsPerThread;

        DispatchConfig reductionConfig(threadsNeeded);
        reductionConfig.Buffer(ping);
        reductionConfig.Buffer(pong);
        reductionConfig.Uniform("elementsToReduce", elementsToReduce);
        reductionConfig.Uniform("elementsPerThread", elementsPerThread);
            int dispatchedNum = 0;
        dispatcher->Dispatch("reduce_doubles.comp", reductionConfig, nullptr, &dispatchedNum);

        *RESULT_BUFFER = pong;
        // The output becomes the input of the next pass.
        std::swap(ping, pong);

        elementsToReduce = dispatchedNum;
        ++passNumber;
    }

    return true;
}

[[nodiscard]]
static double DotDvec3(
    ComputeDispatcher* dispatcher,
    int numElements,
    const std::string& IN_DVEC3_1,
    const std::string& IN_DVEC3_2)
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

        reductionConfig.Buffer(IN_DVEC3_1);
        reductionConfig.Buffer(IN_DVEC3_2);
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
            "dot_dvec3.comp",
            reductionConfig, nullptr, &dispatchedNum);

        // The output becomes the input of the next pass.
        std::swap(ping, pong);

        elementsToReduce = dispatchedNum;
        ++passNumber;
    }


    // important: fails the test if this is not here.
    // this is a static methods, so if you just call it anywhere, you need the reference to the dispatcher
    ActivateContext active(dispatcher->GetBufferManager()->GetOwningContext());


    // If the original input was <= 1 element, there was no dispatch.
    // In that case the result isn't in ping/pong yet.
    //
    // For the normal reduction path, ping contains the final result.
    if (numElements == 1)
    {
        GLuint inputBufferId = 0;

        if (!bufferManager->getBufferId(
                IN_DVEC3_1,
                inputBufferId))
        {
            std::cerr << IN_DVEC3_1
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
        dvec3 v1{};
        dvec3 v2{};

        glBindBuffer(
            GL_SHADER_STORAGE_BUFFER,
            inputBufferId);

        glGetBufferSubData(
            GL_SHADER_STORAGE_BUFFER,
            0,
            sizeof(dvec3),
            &v1);

        glBindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

        GLuint inputBufferId2 = 0;

        if (!bufferManager->getBufferId(
                IN_DVEC3_2,
                inputBufferId2))
        {
            std::cerr << IN_DVEC3_2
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
            sizeof(dvec3),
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

static void AddD3(
    ComputeDispatcher* dispatcher,
    const std::string& SRC_D3,
    const std::string& DST_D3,
    double barrierStiffness
)
{
    ComputeBufferManager* bm = dispatcher->GetBufferManager();

    int numElementsSrc = bm->NumElements(SRC_D3);

    if(numElementsSrc <= 0){
        std::cerr << "src is zero length\n";
        return;
    }

    int numElementsDst = bm->NumElements(DST_D3);

    if(numElementsDst <= 0){
        std::cerr << "dst is zero length\n";
        return;
    }

    if(numElementsDst != numElementsSrc){
        std::cerr << "src and dst not equal\n";
        return;
    }


    DispatchConfig addConfig(numElementsDst);
    addConfig.Buffer(SRC_D3); // todo: segfault if i dont bind the first buffer here
    addConfig.Buffer(DST_D3);
    addConfig.Uniform("numElements", (unsigned int)numElementsDst);
    addConfig.Uniform("barrierStiffnessXD", (double)barrierStiffness);
    dispatcher->Dispatch("add_d3.comp", addConfig);
    
}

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


static double StensilPrefixSum(const std::string& IN_values, const std::string& OUT_values, int numElements, int elementSize, ComputeDispatcher* dispatcher){
    if (numElements <= 0 || elementSize <= 0)
    {
        std::cerr << "Invalid arguments for prefix sum" << std::endl;
        return 9999.0;
    }

    ComputeBufferManager* bufferManager = dispatcher->GetBufferManager();

    DispatchConfig prefixSumConfig(numElements * elementSize);
    prefixSumConfig.Buffer(IN_values);
    prefixSumConfig.Buffer(OUT_values);

    prefixSumConfig.Uniform("numElements", (unsigned int)numElements);
    prefixSumConfig.Uniform("elementSize", (unsigned int)elementSize);

    double elapsed;
    dispatcher->Dispatch("prefix_sum.comp", prefixSumConfig, &elapsed);
    return elapsed;
}

static void printBuffer(std::string name, int numElements, int elementSize, ComputeBufferManager* bufferManager){
    std::vector<unsigned int> inputValues;
    bufferManager->getData(name, inputValues);
    std::cout << name << std::endl;
    for(int i = 0; i < numElements; i++){
        for(int j = i * elementSize; j < i * elementSize + elementSize; j++) {
            std::cout << inputValues[j] << " ";
        }
        std::cout << std::endl;
    }

}

static void CheckGlError(const char* caller)
{
    GLenum err;
    while ((err = glGetError()) != GL_NO_ERROR)
    {
        std::cerr << "OpenGL error after "
                  << caller
                  << ": 0x"
                  << std::hex << err
                  << std::dec
                  << std::endl;
    }
}

static double PrefixScan(
    const std::string& IN_values,
    const std::string& OUT_values,
    int numElements,
    int elementSize,
    ComputeDispatcher* dispatcher)
{
    if (numElements <= 0 || elementSize <= 0)
    {
        std::cerr << "Invalid arguments for prefix scan" << std::endl;
        return 9999.0;
    }

    ensureBuffer<unsigned int>(UTIL_PREFIX_1, numElements * elementSize, dispatcher->GetBufferManager());

    
    DispatchConfig copyInputConfig(numElements * elementSize);
    copyInputConfig.Buffer(IN_values);
    copyInputConfig.Buffer(UTIL_PREFIX_1);

    copyInputConfig.Uniform("numElements", (unsigned int)numElements);
    copyInputConfig.Uniform("elementSize", (unsigned int)elementSize);

    dispatcher->Dispatch("scan_copy.comp", copyInputConfig);

    //printBuffer(UTIL_PREFIX_1, numElements, elementSize, dispatcher->GetBufferManager());

    double elapsed = 0.0;
    bool needCopy = false;
    std::string inputBuffer  = UTIL_PREFIX_1;
    std::string outputBuffer = OUT_values;

    unsigned int logElements = 1;
    unsigned int iteration = 1;
    //std::cout << "numelements="<<numElements<<std::endl;
    //std::cout << "elementSize="<<elementSize<<std::endl;

    while(logElements < numElements){
        
        //std::cout << "iteration, logelements=" << iteration << "," << logElements  << std::endl;

        DispatchConfig config(numElements);

        config.Buffer(inputBuffer);
        config.Buffer(outputBuffer);

        config.Uniform("numElements",(unsigned int)numElements);
        config.Uniform("elementSize",(unsigned int)elementSize);
        config.Uniform("d", (unsigned int)iteration);

        double e = 0.0;
        dispatcher->Dispatch("scan_scan.comp",config,&e);
        elapsed += e;

        //printBuffer(inputBuffer, numElements, elementSize, dispatcher->GetBufferManager());
        //printBuffer(outputBuffer, numElements, elementSize, dispatcher->GetBufferManager());

        // Double buffering
        std::swap(inputBuffer, outputBuffer);
        needCopy = !needCopy;
        
        logElements *= 2;
        iteration++;
    }

    if(outputBuffer == OUT_values){
        //std::cout << "needed copy!!!!!!!!!!!!!!!!!!!!!!!" << std::endl;

        DispatchConfig scanCopyConfig(numElements * elementSize);
        scanCopyConfig.Buffer(inputBuffer);
        scanCopyConfig.Buffer(outputBuffer);

        scanCopyConfig.Uniform("numElements", (unsigned int)numElements);
        scanCopyConfig.Uniform("elementSize", (unsigned int)elementSize);

        dispatcher->Dispatch("scan_copy.comp", scanCopyConfig);
    }

    //printBuffer(OUT_values, numElements, elementSize, dispatcher->GetBufferManager());

    DispatchConfig shiftConfig(numElements * elementSize);
    shiftConfig.Buffer(IN_values);
    shiftConfig.Buffer(OUT_values);

    shiftConfig.Uniform("numElements", (unsigned int)numElements);
    shiftConfig.Uniform("elementSize", (unsigned int)elementSize);

    dispatcher->Dispatch("scan_shift.comp", shiftConfig);

    //printBuffer(OUT_values, numElements, elementSize, dispatcher->GetBufferManager());

    return elapsed;
}


static void Radix(std::string& IN_keys, std::string& IN_values, ComputeDispatcher* dispatcher, int numElements, bool print = false){
    if (numElements <= 0)
    {
        std::cerr << "Cant reduce 0 elements" << std::endl;
        return;
    }

    const int bucketSize = 16; // 2^4

    ComputeBufferManager* bufferManager = dispatcher->GetBufferManager();

    const unsigned int numGroups =
        (numElements + 255) / 256;

    const unsigned int bucketArraySizes = numGroups * bucketSize;

    ensureBuffer<unsigned int>(
        UTIL_BUCKETS1,
        bucketArraySizes,
        bufferManager);

    ensureBuffer<unsigned int>(
        UTIL_BUCKETS2,
        bucketArraySizes,
        bufferManager);

    ensureBuffer<unsigned int>(
        UTIL_KEYS,
        numElements,
        bufferManager);

    ensureBuffer<unsigned int>(
        UTIL_VALUES,
        numElements,
        bufferManager);

    ensureBuffer<unsigned int>(
        UTIL_RANK_1,
        numElements,
        bufferManager);


    std::string SRC_KEY = IN_keys;
    std::string SRC_VALUE = IN_values;

    std::string DST_KEY = UTIL_KEYS;
    std::string DST_VALUE = UTIL_VALUES;

    

    double e;
    double histoTime = 0;
    double prefixTime = 0;
    double scatterTime = 0;

    for (unsigned int shift = 0; shift < 32; shift += 4){

        // faster to calculate buckets into shared memory then write then at once
        // 10x faster than atomic adding into global memory
        DispatchConfig localRadixConfig(/*number of threads to dispatch*/numElements);
        localRadixConfig.Buffer(SRC_KEY);
        localRadixConfig.Buffer(UTIL_BUCKETS1);
        localRadixConfig.Buffer(UTIL_RANK_1);

        localRadixConfig.Uniform("numElements", (unsigned int)numElements);
        localRadixConfig.Uniform("shift", (unsigned int)shift);

        int dispatchedGroups;
        dispatcher->Dispatch("radix_local.comp", localRadixConfig, &e, &dispatchedGroups);
        histoTime += e;


        double e = ComputeUtilities::PrefixScan(UTIL_BUCKETS1, UTIL_BUCKETS2, dispatchedGroups, bucketSize, dispatcher);
        prefixTime += e;

        DispatchConfig scatterConfig(numElements);
        scatterConfig.Buffer(UTIL_BUCKETS2);
        scatterConfig.Buffer(UTIL_BUCKETS1);
        scatterConfig.Buffer(SRC_KEY);
        scatterConfig.Buffer(SRC_VALUE);
        scatterConfig.Buffer(DST_KEY);
        scatterConfig.Buffer(DST_VALUE);
        scatterConfig.Buffer(UTIL_RANK_1);


        scatterConfig.Uniform("numElements", (unsigned int)numElements);
        scatterConfig.Uniform("numBlocks", (unsigned int)dispatchedGroups);
        scatterConfig.Uniform("shift", (unsigned int)shift);

        dispatcher->Dispatch("radix_scatter.comp", scatterConfig, &e);
        scatterTime += e;

        std::swap(SRC_KEY, DST_KEY);
        std::swap(SRC_VALUE, DST_VALUE);
    }

    if(print){
        std::cout << "Elements sorted=" << numElements << std::endl;
        std::cout << "Elapsed time=" << (histoTime + prefixTime + scatterTime) << std::endl;
        std::cout << "Elements sorted=" << numElements << "Histo=" << histoTime << std::endl;
        std::cout << "Elements sorted=" << numElements << "Prefix=" << prefixTime << std::endl;
        std::cout << "Elements sorted=" << numElements << "Scatter=" << scatterTime << std::endl;
    }
}

[[nodiscard]]
static daabb MaxDAABBReduction(
    ComputeDispatcher* dispatcher,
    int numElements,
    const std::string& IN_DAABB)
{
    if (numElements <= 0)
    {
        std::cerr << "Cant reduce 0 elements" << std::endl;
        return daabb();
    }

    ComputeBufferManager* bufferManager = dispatcher->GetBufferManager();

    ensureBuffer<daabb>(
        UTIL_DAABB_BUFFER_1,
        numElements,
        bufferManager);

    ensureBuffer<daabb>(
        UTIL_DAABB_BUFFER_2,
        numElements,
        bufferManager);

    // Benchmark 4/8/16 on your target hardware.
    constexpr int ELEMENTS_PER_THREAD = 4;

    std::string ping = UTIL_DAABB_BUFFER_1;
    std::string pong = UTIL_DAABB_BUFFER_2;

    int elementsToReduce = numElements;
    int passNumber = 0;

    while (elementsToReduce > 1)
    {

        int threadsNeeded =
            (elementsToReduce + ELEMENTS_PER_THREAD - 1)
            / ELEMENTS_PER_THREAD;

        DispatchConfig reductionConfig(threadsNeeded);

        reductionConfig.Buffer(IN_DAABB);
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
            "union_daabb_reduction.comp",
            reductionConfig, nullptr, &dispatchedNum);

        // The output becomes the input of the next pass.
        std::swap(ping, pong);

        elementsToReduce = dispatchedNum;
        ++passNumber;
    }


    std::string resultBuffer;

    if (numElements == 1)
    {
        resultBuffer = IN_DAABB;
    }else{
        resultBuffer = ping;
    }

    GLuint resultBufferId = 0;

    if (!bufferManager->getBufferId(
            resultBuffer,
            resultBufferId))
    {
        std::cerr << resultBuffer
                  << " does not exist."
                  << std::endl;

        return daabb();
    }

    daabb maxDAABB;

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        resultBufferId);

    glGetBufferSubData(
        GL_SHADER_STORAGE_BUFFER,
        0,
        sizeof(daabb),
        &maxDAABB);

    glBindBuffer(
        GL_SHADER_STORAGE_BUFFER,
        0);

    return maxDAABB;
}

public:

    template<typename T>
    static void ensureBuffer(const std::string& requiredBufferName, int requiredNumElements, ComputeBufferManager* bufferManager){
        if(!bufferManager->hasBuffer(requiredBufferName)){
            bufferManager->addBuffer(requiredBufferName);
        }

        int numElementsHelper = bufferManager->NumElements(requiredBufferName);

        if(requiredNumElements > numElementsHelper){
            bufferManager->AppendData(requiredBufferName, std::vector<T>(requiredNumElements - numElementsHelper));
        }else{
            // todo: note: take deeper consideration how we want the lazy buffer evaulations
            bufferManager->UpdateElements(requiredBufferName, requiredNumElements);
        }
    }

    static void TestPrefixSum(ComputeBufferManager* bufferManager, ComputeDispatcher* dispatcher){
        
        int elementSize = 16;
        int numElements = 100;
        
        
        std::string buckets = "inputBuckets";
        std::string bucketsPrefixed = "bucketsPrefixed";
        ComputeUtilities::ensureBuffer<unsigned int>(buckets, numElements * elementSize, bufferManager);
        ComputeUtilities::ensureBuffer<unsigned int>(bucketsPrefixed, numElements * elementSize, bufferManager);

        std::vector<unsigned int> inputData(elementSize * numElements);
        std::vector<unsigned int> outputData(elementSize * numElements);
        for(int i = 0; i < elementSize * numElements; i++){
            inputData[i] = 1;
        }
        bufferManager->setData(buckets, inputData);

        PrefixScan(buckets, bucketsPrefixed, numElements, elementSize, dispatcher);



        std::vector<unsigned int> groundTruth;
        bufferManager->getData(bucketsPrefixed, groundTruth);

        std::cout << "ground truth: "<< std::endl;
        printBuffer(buckets, numElements, elementSize, bufferManager);
        printBuffer(bucketsPrefixed, numElements, elementSize, bufferManager);
        // leaves input data unchanged



        for(int i = 0; i < elementSize * numElements; i++){
            inputData[i] = 1;
            outputData[i] = 0;
        }
        bufferManager->setData(buckets, inputData);
        bufferManager->setData(bucketsPrefixed, outputData);

        PrefixScan(buckets, bucketsPrefixed, numElements, elementSize, dispatcher);

        std::vector<unsigned int> scanResult;
        bufferManager->getData(bucketsPrefixed, scanResult);

        std::cout << "scan results: "<< std::endl;
        printBuffer(buckets, numElements, elementSize, bufferManager);
        printBuffer(bucketsPrefixed, numElements, elementSize, bufferManager);

        for(int i = 0; i < scanResult.size(); i++){
            if(scanResult[i] != groundTruth[i]){
                std::cerr << "prefix sum failed" << std::endl;
                return;
            }
        }

        std::cout << "prefix sum passed "<< std::endl;
    }


    static void TestRadixSort(ComputeBufferManager* bufferManager, ComputeDispatcher* dispatcher){
        const int numKeys = 1000000;

        std::string keys = "keys";
        std::string values = "values";

        ComputeUtilities::ensureBuffer<unsigned int>(
            keys, numKeys, bufferManager);

        ComputeUtilities::ensureBuffer<unsigned int>(
            values, numKeys, bufferManager);

        std::vector<unsigned int> k(numKeys);
        std::vector<unsigned int> v(numKeys);

        // ------------------------------------------------------------
        // Generate random test data
        // ------------------------------------------------------------

        std::mt19937 rng(12345); // fixed seed = reproducible test

        // Keep the key range relatively small so we get many duplicates.
        // This tests stable sorting properly.
        std::uniform_int_distribution<unsigned int> keyDistribution(
            0,
            100000
        );

        for (int i = 0; i < numKeys; ++i)
        {
            k[i] = keyDistribution(rng);
            v[i] = i;
        }

        // ------------------------------------------------------------
        // Create CPU ground truth
        // ------------------------------------------------------------

        std::vector<unsigned int> groundTruthKeys = k;
        std::vector<unsigned int> groundTruthValues = v;

        std::vector<std::pair<unsigned int, unsigned int>> pairs;
        pairs.reserve(numKeys);

        for (int i = 0; i < numKeys; ++i)
        {
            pairs.emplace_back(k[i], v[i]);
        }

        auto start = std::chrono::high_resolution_clock::now();

        std::stable_sort(
            pairs.begin(),
            pairs.end(),
            [](const auto& a, const auto& b)
            {
                return a.first < b.first;
            }
        );

        auto end = std::chrono::high_resolution_clock::now();

        std::chrono::duration<double> elapsed = end - start;

        std::cout << "CPU: " << elapsed.count() << std::endl;


        for (int i = 0; i < numKeys; ++i)
        {
            groundTruthKeys[i] = pairs[i].first;
            groundTruthValues[i] = pairs[i].second;
        }

        // ------------------------------------------------------------
        // Upload test data
        // ------------------------------------------------------------

        bufferManager->setData(keys, k);
        bufferManager->setData(values, v);

        // ------------------------------------------------------------
        // GPU radix sort
        // ------------------------------------------------------------

        ComputeUtilities::Radix(
            keys,
            values,
            dispatcher,
            numKeys
        );

        

        // ------------------------------------------------------------
        // Read GPU result
        // ------------------------------------------------------------

        std::vector<unsigned int> gpuKeys;
        std::vector<unsigned int> gpuValues;

        bufferManager->getData(keys, gpuKeys);
        bufferManager->getData(values, gpuValues);

        // ------------------------------------------------------------
        // Compare against CPU ground truth
        // ------------------------------------------------------------

        bool success = true;

        if (gpuKeys.size() != groundTruthKeys.size())
        {
            std::cerr
                << "Key size mismatch!"
                << "\nGPU:      " << gpuKeys.size()
                << "\nExpected: " << groundTruthKeys.size()
                << std::endl;

            success = false;
        }

        if (gpuValues.size() != groundTruthValues.size())
        {
            std::cerr
                << "Value size mismatch!"
                << "\nGPU:      " << gpuValues.size()
                << "\nExpected: " << groundTruthValues.size()
                << std::endl;

            success = false;
        }

        const size_t count = std::min(
            gpuKeys.size(),
            groundTruthKeys.size()
        );

        for (size_t i = 0; i < count; ++i)
        {
            if (gpuKeys[i] != groundTruthKeys[i] ||
                gpuValues[i] != groundTruthValues[i])
            {
                std::cerr
                    << "\nRADIX SORT FAILED"
                    << "\nMismatch at index: " << i
                    << "\n"
                    << "GPU key:       " << gpuKeys[i]
                    << "\n"
                    << "Expected key:  " << groundTruthKeys[i]
                    << "\n"
                    << "GPU value:     " << gpuValues[i]
                    << "\n"
                    << "Expected value:" << groundTruthValues[i]
                    << std::endl;

                success = false;
                break;
            }
        }

        if (success)
        {
            std::cout
                << "RADIX SORT PASSED"
                << "\nElements: " << numKeys
                << std::endl;
        }

    }

};
