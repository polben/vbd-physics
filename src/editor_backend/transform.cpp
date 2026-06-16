#include "transform.h"

#include "axis_bound.h"
#include "scalars_math.h"
#include "bounding_box.h"

#include <memory>
#include <vector>
#include <iostream>

Transform::Transform(){
    position = float3::Zero;
    rotation = quaternion::Identity;

    boundingBoxes.push_back(std::make_unique<AxisBound>(0));
    boundingBoxes.push_back(std::make_unique<AxisBound>(1));
    boundingBoxes.push_back(std::make_unique<AxisBound>(2));
    
}

void Transform::update(Input& input) {


    renderLines.clear();
    renderLineColors.clear();

    for(std::unique_ptr<BoundingBox>& bb : boundingBoxes){
        bb->input(this, input);

        std::vector<float3> bbLines = bb->getRenderLines();
        std::vector<float3> bbColors = bb->getRenderLineColors();

        renderLines.insert(
            renderLines.end(),
            bbLines.begin(),
            bbLines.end()
        );

        renderLineColors.insert(
            renderLineColors.end(),
            bbColors.begin(),
            bbColors.end()
        );
    }

    std::cout << "transform update" << std::endl;
    onUpdate();


    const float axisLength = 1.0f;

    // X axis - red
    renderLines.push_back(position);
    renderLines.push_back(position + float3(axisLength, 0.0f, 0.0f));
    renderLineColors.push_back(float3(1.0f, 0.0f, 0.0f));
    renderLineColors.push_back(float3(1.0f, 0.0f, 0.0f));

    // Y axis - green
    renderLines.push_back(position);
    renderLines.push_back(position + float3(0.0f, axisLength, 0.0f));
    renderLineColors.push_back(float3(0.0f, 1.0f, 0.0f));
    renderLineColors.push_back(float3(0.0f, 1.0f, 0.0f));

    // Z axis - blue
    renderLines.push_back(position);
    renderLines.push_back(position + float3(0.0f, 0.0f, axisLength));
    renderLineColors.push_back(float3(0.0f, 0.0f, 1.0f));
    renderLineColors.push_back(float3(0.0f, 0.0f, 1.0f));

    std::vector<float3> additionalRenderLines = onRenderLines();
    std::vector<float3> additionalRenderLineColors = onRenderLineColors();


    renderLines.insert(
        renderLines.end(),
        additionalRenderLines.begin(),
        additionalRenderLines.end()
    );

    renderLineColors.insert(
        renderLineColors.end(),
        additionalRenderLineColors.begin(),
        additionalRenderLineColors.end()
    );

}


std::vector<float3> Transform::getRenderLineColors(){
    return renderLineColors;
}

std::vector<float3> Transform::getRenderLines(){
    return renderLines;
}