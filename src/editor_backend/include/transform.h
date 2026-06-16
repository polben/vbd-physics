#pragma once

#include "bounding_box.h"
#include "scalars_math.h"
#include <memory>
#include <vector>
#include "input.h"

class Transform{

public:
    Transform();

    void update(Input& input);
    virtual void onUpdate() {};

    std::vector<float3> getRenderLines();
    std::vector<float3> getRenderLineColors();

    void updatePosition(float3 positionDelta){
        this->position = this->position + positionDelta;
    }

    quaternion getRotation(){ return rotation; }
    float3 getPosition(){ return position; }

protected:
    virtual std::vector<float3> onRenderLines() {
        return std::vector<float3>();
    };
    virtual std::vector<float3> onRenderLineColors() {
        return std::vector<float3>();
    };


    // decentralized tracing
private:

    std::vector<Transform*> children;
    std::vector<std::unique_ptr<BoundingBox>> boundingBoxes;

protected:
    float3 position;
    quaternion rotation;

    std::vector<float3> renderLines;
    std::vector<float3> renderLineColors;
};