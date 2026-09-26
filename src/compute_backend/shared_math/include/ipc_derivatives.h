#pragma once


#include "double_math.h"

namespace SharedMath{

    //begin
    static dvec3 gravity_derivative(dvec3 x, dvec3 gravity, double mass){
        return mass * -gravity;
    }
    //end

    //begin
    static dvec3 inerta_derivative(dvec3 x, dvec3 x0, dvec3 v0, double dt, double mass){
        dvec3 predictedPos = x0 + v0 * dt;
        dvec3 displacement = x - predictedPos;
        return displacement * mass;
    }
    //end

    //begin
    static dvec3x2 spring_derivative(dvec3 s0, dvec3 s1, double restLength, double springStiffness){
        dvec3x2 Gs;


        return Gs;
    };
    //end


}