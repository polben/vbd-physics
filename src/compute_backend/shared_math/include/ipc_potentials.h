#pragma once


#include "double_math.h"


namespace SharedMath{
    inline double abs(double v){
        return std::abs(v);
    }

    //begin
    static double gravity_potential(dvec3 x, dvec3 gravity, double mass){
        return -dot(x, gravity) * mass;
    }
    //end

    //begin
    static double inerta_potential(dvec3 x, dvec3 x0, dvec3 v0, double dt, double mass){
        dvec3 predictedPos = x0 + v0 * dt;
        dvec3 displacement = x - predictedPos;
        return dot(displacement, displacement) * mass * 0.5;
    }
    //end

    
    //begin
    static double spring_potential(dvec3 s0, dvec3 s1, double restLength, double springStiffness){
        double d = length(s0 - s1);
        double dx = abs(d - restLength);
        double Es = dx * springStiffness;
        return Es;
    }
    //end
}


namespace SharedMath {
    //begin
    static dvec3 TestTokenDvec3(dvec3 a, double b){
        return dvec3(b, b, b) + a;    
    }
    //end
}