#pragma once


#include "double_math.h"


namespace SharedMath{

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

    

}


namespace SharedMath {
    //begin
    static dvec3 TestTokenDvec3(dvec3 a, double b){
        return dvec3(b, b, b) + a;    
    }
    //end
}