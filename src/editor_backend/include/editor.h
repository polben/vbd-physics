#pragma once

#include "scalars_math.h"
#include "transform.h"

#include <vector>
#include <memory>
#include "input.h"

class Editor {

public:
    Editor();

    std::vector<float3> getRenderLines(); 
    std::vector<float3> getRenderColors(); 

    void update(Input& input);

    void castRay(ray r);
    
private:
    std::vector<std::unique_ptr<Transform>> transforms;
};