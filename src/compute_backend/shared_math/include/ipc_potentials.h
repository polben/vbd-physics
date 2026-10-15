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

    static double signed_tetrahedron_volume(dvec3 v0, dvec3 v1, dvec3 v2, dvec3 v3) {
        dvec3 e1 = v1 - v0;
        dvec3 e2 = v2 - v0;
        dvec3 e3 = v3 - v0;

        return dot(e1, cross(e2, e3)) / 6.0;
    }


    static double volume_potential(dvec3 v0, dvec3 v1, dvec3 v2, dvec3 v3, double restVolume, double volumeStiffness){
        double Vsigned = signed_tetrahedron_volume(v0, v1, v2, v3);
        double Vdiff = restVolume - Vsigned;
        return 0.5 * volumeStiffness * Vdiff * Vdiff;
    }
}


namespace SharedMath {
    static dvec3 TestTokenDvec3(dvec3 a, double b){
        return dvec3(b, b, b) + a;    
    }
}