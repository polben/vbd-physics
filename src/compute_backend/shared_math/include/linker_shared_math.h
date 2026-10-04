#include "double_math.h"

namespace SharedMath{

    struct LinkerTestStruct{
        dvec3 value;
        double weight;
    };

    //begin
    static LinkerTestStruct linker_test_function(
        dvec3 value,
        double weight)
    {
        LinkerTestStruct result;
        result.value = value;
        result.weight = weight;

        return result;
    }
    //end

}
