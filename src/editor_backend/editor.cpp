#include "editor.h"

#include <iostream>
#include <memory>

#include "transform.h"
#include "input.h"

Editor::Editor() {
    std::cout << "Editor created" << std::endl;

    
    transforms.push_back(std::make_unique<Transform>());
}

void Editor::castRay(ray r){

}

std::vector<float3> Editor::getRenderColors() {
    std::vector<float3> colors;

    for (const std::unique_ptr<Transform>& transform : transforms) {
        std::vector<float3> transformColors = transform->getRenderLineColors();

        colors.insert(
            colors.end(),
            transformColors.begin(),
            transformColors.end()
        );
    }

    return colors;
}

std::vector<float3> Editor::getRenderLines() {
    std::vector<float3> lines;

    for (const std::unique_ptr<Transform>& transform : transforms) {
        std::vector<float3> transformLines = transform->getRenderLines();

        lines.insert(
            lines.end(),
            transformLines.begin(),
            transformLines.end()
        );
    }

    return lines;
}

void Editor::update(Input& input) {
    std::cout << "Editor updating" << std::endl;

    for (std::unique_ptr<Transform>& transform : transforms) {
        transform->update(input);
    }
}