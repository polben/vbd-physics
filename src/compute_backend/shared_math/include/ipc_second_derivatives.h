#pragma once


#include "double_math.h"

namespace SharedMath{

    //begin
    static idmat3 inerta_hessian(uint idx, double mass){
        idmat3 Mij;
        Mij.r = idx;
        Mij.c = idx;
        
        // derivative: (x - x0 - v0 * dt) * mass
        // hessian wrt. x is mass * I
        Mij.m = dmat3(
            dvec3(1,0,0), 
            dvec3(0,1,0), 
            dvec3(0,0,1)) * mass;

        return Mij;
    }
    //end

    //begin
    static dmat3x2x2 spring_hessian(dvec3 s0, dvec3 s1, double restLength, double springStiffness){
        dmat3x2x2 Hs;


        return Hs;
    }
    //end


}