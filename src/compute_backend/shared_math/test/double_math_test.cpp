#include <cmath>
#include <gtest/gtest.h>

#include "double_math.h"

TEST(CpuDoubleMathTest, DVec3UnaryMinus)
{
    dvec3 a(1.0, -2.0, 3.0);

    dvec3 result = -a;

    EXPECT_DOUBLE_EQ(result.x, -1.0);
    EXPECT_DOUBLE_EQ(result.y, 2.0);
    EXPECT_DOUBLE_EQ(result.z, -3.0);
}


TEST(CpuDoubleMathTest, DVec3Addition)
{
    dvec3 a(1.0, 2.0, 3.0);
    dvec3 b(4.0, 5.0, 6.0);

    dvec3 result = a + b;

    EXPECT_DOUBLE_EQ(result.x, 5.0);
    EXPECT_DOUBLE_EQ(result.y, 7.0);
    EXPECT_DOUBLE_EQ(result.z, 9.0);
}


TEST(CpuDoubleMathTest, DVec3Subtraction)
{
    dvec3 a(5.0, 7.0, 9.0);
    dvec3 b(1.0, 2.0, 3.0);

    dvec3 result = a - b;

    EXPECT_DOUBLE_EQ(result.x, 4.0);
    EXPECT_DOUBLE_EQ(result.y, 5.0);
    EXPECT_DOUBLE_EQ(result.z, 6.0);
}


TEST(CpuDoubleMathTest, DVec3AdditionAssignment)
{
    dvec3 a(1.0, 2.0, 3.0);
    dvec3 b(4.0, 5.0, 6.0);

    a += b;

    EXPECT_DOUBLE_EQ(a.x, 5.0);
    EXPECT_DOUBLE_EQ(a.y, 7.0);
    EXPECT_DOUBLE_EQ(a.z, 9.0);
}


TEST(CpuDoubleMathTest, DVec3SubtractionAssignment)
{
    dvec3 a(5.0, 7.0, 9.0);
    dvec3 b(1.0, 2.0, 3.0);

    a -= b;

    EXPECT_DOUBLE_EQ(a.x, 4.0);
    EXPECT_DOUBLE_EQ(a.y, 5.0);
    EXPECT_DOUBLE_EQ(a.z, 6.0);
}


TEST(CpuDoubleMathTest, DVec3ScalarMultiplication)
{
    dvec3 a(1.0, 2.0, 3.0);

    a *= 2.0;

    EXPECT_DOUBLE_EQ(a.x, 2.0);
    EXPECT_DOUBLE_EQ(a.y, 4.0);
    EXPECT_DOUBLE_EQ(a.z, 6.0);
}


TEST(CpuDoubleMathTest, DVec3ScalarDivision)
{
    dvec3 a(2.0, 4.0, 6.0);

    a /= 2.0;

    EXPECT_DOUBLE_EQ(a.x, 1.0);
    EXPECT_DOUBLE_EQ(a.y, 2.0);
    EXPECT_DOUBLE_EQ(a.z, 3.0);
}


TEST(CpuDoubleMathTest, DVec3LengthNormDot)
{
    dvec3 a(1, 1, 1);

    double l = length(a);

    EXPECT_DOUBLE_EQ(l, std::sqrt(3.0));

    a = dvec3(0);
    a.x = 2;

    l = length(a);

    EXPECT_DOUBLE_EQ(l, 2.0);

    dvec3 n = dvec3(2,0,0);
    n = normalize(n);

    EXPECT_DOUBLE_EQ(n.x, 1);
    EXPECT_DOUBLE_EQ(n.y, 0);
    EXPECT_DOUBLE_EQ(n.z, 0);

}

