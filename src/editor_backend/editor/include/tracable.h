#pragma once


#include <vector>
#include "obb.h"
#include "scalars_math.h"

class Tracable{

public:
    Tracable();

    virtual std::vector<obb> GetOBBs() = 0;

    aabb TotalAABB(){
        std::vector<obb> obs = GetOBBs();
        aabb bound = aabb::Inverted;

        if(obs.empty()){
            return aabb(-float3::One / 2, float3::One / 2);
        }

        for(obb& ob : obs){
            bound.GrowToFit(ob.BoundAABB());
        }

        return bound;
    }
};