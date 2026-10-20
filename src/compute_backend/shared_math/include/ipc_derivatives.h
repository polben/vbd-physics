#pragma once


#include "double_math.h"
#include "ipc_potentials.h"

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

    static dvec3x4 signed_tetrahedron_volume_derivative(
        dvec3 v0,
        dvec3 v1,
        dvec3 v2,
        dvec3 v3)
    {
        dvec3x4 Gvol;

        Gvol.e1 = (1.0 / 6.0) * cross(v2 - v0, v3 - v0);
        Gvol.e2 = (1.0 / 6.0) * cross(v3 - v0, v1 - v0);
        Gvol.e3 = (1.0 / 6.0) * cross(v1 - v0, v2 - v0);

        Gvol.e0 = -(Gvol.e1 + Gvol.e2 + Gvol.e3);

        return Gvol;
    }


    static dvec3x4 volume_potential_derivative(dvec3 v0, dvec3 v1, dvec3 v2, dvec3 v3, double restVolume, double volumeStiffness){
        
        double V = signed_tetrahedron_volume(v0, v1, v2, v3);

        double dEdV = volumeStiffness * (V - restVolume);

        dvec3x4 Gvol = signed_tetrahedron_volume_derivative(
            v0, v1, v2, v3
        );

        Gvol.e0 *= dEdV;
        Gvol.e1 *= dEdV;
        Gvol.e2 *= dEdV;
        Gvol.e3 *= dEdV;

        return Gvol;

    }

    static double volume_barrier_derivative(
        double Vcurrent,
        double volumeEpsilon)
    {
        if (Vcurrent >= volumeEpsilon) {
            return 0.0;
        }

        if (Vcurrent <= 0.0) {
            return -99999999.9;
        }

        double x = Vcurrent / volumeEpsilon;

        return (-1.0 / x + 2.0 - x) / volumeEpsilon;
    }

    static dvec3x4 volume_barrier_potential_derivative(
        dvec3 v0,
        dvec3 v1,
        dvec3 v2,
        dvec3 v3,
        double volumeEpsilon,
        double volumeBarrierStiffness)
    {
        double V = signed_tetrahedron_volume(v0, v1, v2, v3);

        double dEdV = volumeBarrierStiffness *
            volume_barrier_derivative(V, volumeEpsilon);

        dvec3x4 Gvol = signed_tetrahedron_volume_derivative(
            v0, v1, v2, v3
        );

        Gvol.e0 *= dEdV;
        Gvol.e1 *= dEdV;
        Gvol.e2 *= dEdV;
        Gvol.e3 *= dEdV;

        return Gvol;
    }

    static dvec3 grab_potential_derivative(dvec3 currentPos, dvec3 targetPos, double grabstiffness){
        return grabstiffness * (currentPos - targetPos);
    }

}