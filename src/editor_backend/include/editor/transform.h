#pragma once

#include "graphics_data.h"
#include "line_utils.h"
#include "scalars_math.h"
#include <memory>
#include <vector>
#include "input.h"

#include <iostream>
#include "widget/widgets/base_widget.h"

#include <algorithm>

class Transform {
public:
    explicit Transform(Transform* parent = nullptr);

    virtual ~Transform() = default;


    template <typename T, typename... Args>
    BaseWidget* addWidget(Args&&... args) {
        std::unique_ptr<BaseWidget> widget = std::make_unique<T>(this, std::forward<Args>(args)...);
        widgets.push_back(std::move(widget));
        return widgets.back().get();
    }

    Transform* getParent() const {
        return parent;
    }


    std::vector<Transform*> getChildren(){
        return children;
    }

    void addChild(Transform* child){
        children.push_back(child);
    }

    void removeChild(Transform* child){

        auto it = std::find(children.begin(), children.end(), child);
        if(it != children.end()){
            children.erase(it);
        }

    }

    std::vector<std::unique_ptr<BaseWidget>>& getWidgets(){
        return widgets;
    }

    GraphicsData drawWidgets( Input& input, bool showBoundingBoxes = true){

        GraphicsData drawData;

        for(std::unique_ptr<BaseWidget>& childWidget : widgets){
            drawData.Add(childWidget->getRenderData(showBoundingBoxes, input.deltaTime));
        }

        return drawData;
    }

    int input(Input& input, std::vector<BaseWidget*> selectedWidgets) {

        for(std::unique_ptr<BaseWidget>& widget : this->getWidgets()){
            if(std::find(selectedWidgets.begin(), selectedWidgets.end(), widget.get()) != selectedWidgets.end()){
                widget->interact(input);
            }
        }

        return 0;
    }

    float3 getPosition(){
        return position;
    }

    quaternion getRotation(){
        return rotation;
    }

    void setPosition(float3 position){
        this->position = position;
    }

    void setRotation(quaternion rotation){
        this->rotation = rotation;
    }

private:
    Transform* parent = nullptr;
    std::vector<Transform*> children;
    std::vector<std::unique_ptr<BaseWidget>> widgets;

protected:
    float3 position;
    quaternion rotation;
    bool traceSelected;
};