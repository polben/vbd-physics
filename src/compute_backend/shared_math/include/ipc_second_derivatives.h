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

        dvec3 r = s0 - s1;
        double d = length(r);

        if (d > 1e-12)
        {
            dvec3 n = r / d;

            // n * n^T
            dmat3 nnT = outerProduct(n, n);

            // Identity matrix
            dmat3 I = dmat3(dvec3(1,0,0), dvec3(0,1,0), dvec3(0,0,1));

            dmat3 K =
                springStiffness *
                (nnT + (d - restLength) / d * (I - nnT));

            Hs.m00 =  K;
            Hs.m01 = -K;
            Hs.m10 = -K;
            Hs.m11 =  K;
        }
        else
        {
            // todo: dmat3 zero(dvec3(0), dvec3(0), dvec3(0)) does not compile in glsl, its c++ style ctor
            dmat3 zero = dmat3(dvec3(0), dvec3(0), dvec3(0));

            Hs.m00 = zero;
            Hs.m01 = zero;
            Hs.m10 = zero;
            Hs.m11 = zero;
        }

        return Hs;

    }
}