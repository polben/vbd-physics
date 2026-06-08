#pragma once

#include "float3_renderer.h"
#include "scalars_math.h"
#include "data.h"

#include <vector>

class CircleRenderer : public Float3Renderer
{
public:
    CircleRenderer();

protected:
    bool onRender(Camera& camera) override;
    bool onInit() override;
    void onRelease() override;

private:
    std::vector<float3> positions;
    std::vector<particleinfo> particleInfos;
};