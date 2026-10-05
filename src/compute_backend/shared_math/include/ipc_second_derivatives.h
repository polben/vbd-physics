#pragma once


#include "double_math.h"

namespace SharedMath{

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

    static dmat3 ground_field_hessian(dvec3 x, double groundHeight, double groundStiffness){
        double h = (groundHeight - x.y);
        
        dmat3 Hground_field = dmat3(dvec3(0), dvec3(0), dvec3(0));

        if(h <= 0){
            return Hground_field; // 0
        }else{
            Hground_field[1][1] = h * groundStiffness;
            return Hground_field;
        }
    };

    static dmat3x2x2 spring_hessian(dvec3 s0, dvec3 s1, double restLength, double springStiffness){
        dmat3x2x2 Hs;


        return Hs;
    }
}