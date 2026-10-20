#pragma once


#include "double_math.h"
#include "ipc_derivatives.h"
#include "ipc_potentials.h"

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

    static dmat3 cross_matrix(dvec3 v)
    {
        // Matrix satisfying skew_matrix(v) * x == cross(v, x)
        return dmat3(
            dvec3( 0.0,  v.z, -v.y),
            dvec3(-v.z,  0.0,  v.x),
            dvec3( v.y, -v.x,  0.0)
        );
    }

    // note: geometric hessian
    static dmat3x4x4 signed_tetrahedron_volume_second_derivative(
        dvec3 v0,
        dvec3 v1,
        dvec3 v2,
        dvec3 v3)
    {
        const double inv6 = 1.0 / 6.0;

        dvec3 a = v1 - v0;
        dvec3 b = v2 - v0;
        dvec3 c = v3 - v0;

        dmat3 Sa = cross_matrix(a);
        dmat3 Sb = cross_matrix(b);
        dmat3 Sc = cross_matrix(c);

        // Explicitly initialize all blocks to zero.
        dmat3 Z = dmat3(dvec3(0), dvec3(0), dvec3(0));

        dmat3x4x4 Hv;

        Hv.m00 = Z; Hv.m01 = Z; Hv.m02 = Z; Hv.m03 = Z;
        Hv.m10 = Z; Hv.m11 = Z; Hv.m12 = Z; Hv.m13 = Z;
        Hv.m20 = Z; Hv.m21 = Z; Hv.m22 = Z; Hv.m23 = Z;
        Hv.m30 = Z; Hv.m31 = Z; Hv.m32 = Z; Hv.m33 = Z;

        // Off-diagonal blocks among vertices 1, 2, and 3.
        Hv.m12 = (-inv6) * Sc;
        Hv.m13 =   inv6  * Sb;
        Hv.m23 = (-inv6) * Sa;

        Hv.m21 = -Hv.m12;
        Hv.m31 = -Hv.m13;
        Hv.m32 = -Hv.m23;

        // Blocks involving vertex 0.
        Hv.m10 = -Hv.m12 - Hv.m13;
        Hv.m20 = -Hv.m21 - Hv.m23;
        Hv.m30 = -Hv.m31 - Hv.m32;

        Hv.m01 = -Hv.m10;
        Hv.m02 = -Hv.m20;
        Hv.m03 = -Hv.m30;

        Hv.m00 = Z;

        return Hv;
    }

    static dmat3x4x4 volume_potential_second_derivative(
        dvec3 v0,
        dvec3 v1,
        dvec3 v2,
        dvec3 v3,
        double restVolume,
        double volumeStiffness)
    {
        // Signed volume.
        double V = signed_tetrahedron_volume(v0, v1, v2, v3);

        // First derivative of the energy with respect to volume.
        double dEdV = volumeStiffness * (V - restVolume);

        // Second derivative of the energy with respect to volume.
        double d2EdV2 = volumeStiffness;

        // Geometric gradient and Hessian of the signed volume.
        dvec3x4 Gvol = signed_tetrahedron_volume_derivative(
            v0, v1, v2, v3
        );

        dmat3x4x4 Hv = signed_tetrahedron_volume_second_derivative(
            v0, v1, v2, v3
        );

        dvec3 g[4] = {
            Gvol.e0, Gvol.e1, Gvol.e2, Gvol.e3
        };

        // Assemble the energy Hessian:
        //
        // H_ij = E''(V) * g_i * g_j^T + E'(V) * Hv_ij

        dmat3x4x4 H;

        H.m00 = d2EdV2 * outerProduct(g[0], g[0]) + dEdV * Hv.m00;
        H.m01 = d2EdV2 * outerProduct(g[0], g[1]) + dEdV * Hv.m01;
        H.m02 = d2EdV2 * outerProduct(g[0], g[2]) + dEdV * Hv.m02;
        H.m03 = d2EdV2 * outerProduct(g[0], g[3]) + dEdV * Hv.m03;

        H.m10 = d2EdV2 * outerProduct(g[1], g[0]) + dEdV * Hv.m10;
        H.m11 = d2EdV2 * outerProduct(g[1], g[1]) + dEdV * Hv.m11;
        H.m12 = d2EdV2 * outerProduct(g[1], g[2]) + dEdV * Hv.m12;
        H.m13 = d2EdV2 * outerProduct(g[1], g[3]) + dEdV * Hv.m13;

        H.m20 = d2EdV2 * outerProduct(g[2], g[0]) + dEdV * Hv.m20;
        H.m21 = d2EdV2 * outerProduct(g[2], g[1]) + dEdV * Hv.m21;
        H.m22 = d2EdV2 * outerProduct(g[2], g[2]) + dEdV * Hv.m22;
        H.m23 = d2EdV2 * outerProduct(g[2], g[3]) + dEdV * Hv.m23;

        H.m30 = d2EdV2 * outerProduct(g[3], g[0]) + dEdV * Hv.m30;
        H.m31 = d2EdV2 * outerProduct(g[3], g[1]) + dEdV * Hv.m31;
        H.m32 = d2EdV2 * outerProduct(g[3], g[2]) + dEdV * Hv.m32;
        H.m33 = d2EdV2 * outerProduct(g[3], g[3]) + dEdV * Hv.m33;

        return H;
    }


    static double volume_barrier_second_derivative(
        double Vcurrent,
        double volumeEpsilon)
    {
        if (Vcurrent >= volumeEpsilon) {
            return 0.0;
        }

        if (Vcurrent <= 0.0) {
            return 99999999.9;
        }

        double x = Vcurrent / volumeEpsilon;

        return (1.0 / (x * x) - 1.0)
            / (volumeEpsilon * volumeEpsilon);
    }

    static dmat3x4x4 volume_barrier_potential_second_derivative(
        dvec3 v0,
        dvec3 v1,
        dvec3 v2,
        dvec3 v3,
        double volumeEpsilon,
        double volumeBarrierStiffness)
    {
        // Signed volume.
        double V = signed_tetrahedron_volume(v0, v1, v2, v3);

        // First and second derivatives of the energy with respect to volume.
        double dEdV = volumeBarrierStiffness *
            volume_barrier_derivative(V, volumeEpsilon);

        double d2EdV2 = volumeBarrierStiffness *
            volume_barrier_second_derivative(V, volumeEpsilon);

        // Geometric gradient and Hessian of the signed volume.
        dvec3x4 Gvol = signed_tetrahedron_volume_derivative(
            v0, v1, v2, v3
        );

        dmat3x4x4 Hv = signed_tetrahedron_volume_second_derivative(
            v0, v1, v2, v3
        );

        dvec3 g[4] = {Gvol.e0, Gvol.e1, Gvol.e2, Gvol.e3};

        // Assemble the barrier energy Hessian:
        //
        // H_ij = E''(V) * g_i * g_j^T + E'(V) * Hv_ij

        dmat3x4x4 H;

        H.m00 = d2EdV2 * outerProduct(g[0], g[0]) + dEdV * Hv.m00;
        H.m01 = d2EdV2 * outerProduct(g[0], g[1]) + dEdV * Hv.m01;
        H.m02 = d2EdV2 * outerProduct(g[0], g[2]) + dEdV * Hv.m02;
        H.m03 = d2EdV2 * outerProduct(g[0], g[3]) + dEdV * Hv.m03;

        H.m10 = d2EdV2 * outerProduct(g[1], g[0]) + dEdV * Hv.m10;
        H.m11 = d2EdV2 * outerProduct(g[1], g[1]) + dEdV * Hv.m11;
        H.m12 = d2EdV2 * outerProduct(g[1], g[2]) + dEdV * Hv.m12;
        H.m13 = d2EdV2 * outerProduct(g[1], g[3]) + dEdV * Hv.m13;

        H.m20 = d2EdV2 * outerProduct(g[2], g[0]) + dEdV * Hv.m20;
        H.m21 = d2EdV2 * outerProduct(g[2], g[1]) + dEdV * Hv.m21;
        H.m22 = d2EdV2 * outerProduct(g[2], g[2]) + dEdV * Hv.m22;
        H.m23 = d2EdV2 * outerProduct(g[2], g[3]) + dEdV * Hv.m23;

        H.m30 = d2EdV2 * outerProduct(g[3], g[0]) + dEdV * Hv.m30;
        H.m31 = d2EdV2 * outerProduct(g[3], g[1]) + dEdV * Hv.m31;
        H.m32 = d2EdV2 * outerProduct(g[3], g[2]) + dEdV * Hv.m32;
        H.m33 = d2EdV2 * outerProduct(g[3], g[3]) + dEdV * Hv.m33;

        return H;
    }

    static dmat3 grab_potential_second_derivative(double grabstiffness){
        dmat3 Hgrab;

        Hgrab[0] = dvec3(grabstiffness, 0, 0);
        Hgrab[1] = dvec3(0, grabstiffness, 0);
        Hgrab[2] = dvec3(0, 0, grabstiffness);

        return Hgrab;
    }
}

