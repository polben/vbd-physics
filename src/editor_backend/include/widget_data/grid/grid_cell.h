#pragma once

#include "scalars_math.h"

class GridCell{
public:
    GridCell(int x, int y, int z) : gridCoord(x,y,z){

    }

    GridCell(int3 id) : gridCoord(id.x, id.y, id.z){
        
    }

   

    void setSize(float3 newSize){
        this->size = newSize;
    }

    int3 gridCoord;
    float3 size;
private:
};