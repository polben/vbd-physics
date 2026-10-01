#pragma once

#include "double_math.h"
#include <gtest/gtest.h>


namespace SharedMath{

    static inline void ASSERT_DVEC3(dvec3 a, dvec3 b, double etol = 1e-10){
        ASSERT_NEAR(a.x, b.x, etol);
        ASSERT_NEAR(a.y, b.y, etol);
        ASSERT_NEAR(a.z, b.z, etol);
    }

    static inline void ASSERT_DMAT3(dmat3 a, dmat3 b, double etol = 1e-10){
        ASSERT_DVEC3(a.c0, b.c0, etol);
        ASSERT_DVEC3(a.c1, b.c1, etol);
        ASSERT_DVEC3(a.c2, b.c2, etol);
    }
}