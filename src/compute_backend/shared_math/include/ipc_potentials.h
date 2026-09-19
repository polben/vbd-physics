#pragma once


#include "double_math.h"


namespace SharedMath{

    //begin
    static dvec3 TestTokenDvec3(dvec3 a, double b){
        return dvec3(b, b, b) + a;    
    }
    //end
    
    //begin
    static dvec3 gravity_potential(dvec3 v0, dvec3 gravity){
        return dot(v0, gravity);
    }
    //end

    //begin
    static double barrier(double d, double dhat){
        return 0;
    }
    //end
    
}