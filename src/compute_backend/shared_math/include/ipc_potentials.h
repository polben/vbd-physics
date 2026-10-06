#pragma once


#include "double_math.h"


namespace SharedMath{
    inline double abs(double v){
        return std::abs(v);
    }

    static double gravity_potential(dvec3 x, dvec3 gravity, double mass){
        return -dot(x, gravity) * mass;
    }

    static double inerta_potential(dvec3 x, dvec3 x0, dvec3 v0, double dt, double mass){
        dvec3 predictedPos = x0 + v0 * dt;
        dvec3 displacement = x - predictedPos;
        return dot(displacement, displacement) * mass * 0.5;
    }

    static double spring_potential(dvec3 s0, dvec3 s1, double restLength, double springStiffness){
        double d = length(s0 - s1);
        double dx = abs(d - restLength);
        double Es = 0.5 * dx * dx * springStiffness;
        return Es;
    }

    static double ground_field(dvec3 x, double groundHeight, double groundStiffness){
        // lets make it twice smoothly differentiable
        double h = (groundHeight - x.y);

        double Eground_field = h * h * h / 6.0;

        if(h <= 0){
            return 0.0;
        }else{
            return Eground_field * groundStiffness;
        }
    }
}


namespace SharedMath {
    static dvec3 TestTokenDvec3(dvec3 a, double b){
        return dvec3(b, b, b) + a;    
    }
}