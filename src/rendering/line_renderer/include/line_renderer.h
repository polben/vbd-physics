#pragma once

#include "float3_renderer.h"
#include "scalars_math.h"

#include <vector>

class LineRenderer : public Float3Renderer
{
public:
    LineRenderer();

    
protected:
    bool onRender(Camera& camera) override;
    bool onInit() override;
    void onRelease() override;

private:
    std::vector<float3> positions;
    std::vector<float3> colors;
};