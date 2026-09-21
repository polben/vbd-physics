#pragma once

#include "double_math.h"
#include <gtest/gtest.h>


namespace SharedMath{

    static inline void ASSERT_DVEC3(dvec3 a, dvec3 b, double etol = 1e-10){
        ASSERT_NEAR(a.x, b.x, etol);
        ASSERT_NEAR(a.y, b.y, etol);
        ASSERT_NEAR(a.z, b.z, etol);
    }
}