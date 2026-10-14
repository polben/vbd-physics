#pragma once


#include "double_math.h"

namespace SharedMath{

    static dvec3 gravity_derivative(dvec3 x, dvec3 gravity, double mass){
        return mass * -gravity;
    }

    static dvec3 inerta_derivative(dvec3 x, dvec3 x0, dvec3 v0, double dt, double mass){
        dvec3 predictedPos = x0 + v0 * dt;
        dvec3 displacement = x - predictedPos;
        return displacement * mass;
    }

    static dvec3x2 spring_derivative(dvec3 s0, dvec3 s1, double restLength, double springStiffness){
        dvec3x2 Gs;

        dvec3 dx = s0 - s1;
        double d = length(dx);
        double stretch = d - restLength;

        // note: i had this as 1e-1, typo, same for hessian
        if(d > 1e-12){
            dvec3 dir = dx / d;
            
            Gs.e0 = dir * stretch * springStiffness;
            Gs.e1 = -dir * stretch * springStiffness;

        }else{
            Gs.e0 = dvec3(0);
            Gs.e1 = dvec3(0);
        }

        return Gs;
    };

    static dvec3 ground_field_derivative(dvec3 x, double groundHeight, double groundStiffness){
        double h = (groundHeight - x.y);

        double Gground_y = h * h / 2.0;
        dvec3 Gground_gradient = dvec3(0, -1, 0);

        if(h <= 0){
            return dvec3(0);
        }else{
            return Gground_gradient * Gground_y * groundStiffness;
        }
    }
}