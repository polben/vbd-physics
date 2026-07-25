#pragma once

#include "graphics_data.h"
#include "scalars_math.h"
#include <memory>
#include <vector>
#include "user_input.h"

#include "base_widget.h"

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


    void RemoveWidget(BaseWidget* widget){
        widgetsToRemove.push_back(widget);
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

    std::vector<BaseWidget*>& getWidgetsToRemove(){
        return widgetsToRemove;
    }


    GraphicsData drawWidgets( UserInput* input, bool showBoundingBoxes = true){

        GraphicsData drawData;

        for(int i = widgets.size() - 1; i >= 0; i--){
            drawData.Add(widgets[i]->getRenderData(showBoundingBoxes, input->deltaTime));

        }

        return drawData;
    }

    int input(UserInput* input, std::vector<BaseWidget*> selectedWidgets) {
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

    float3 TransformPoint(float3 position){
        return rotation * position + this->position;
    }

    float3 InverseTransformPoint(float3 position){
        return quaternion::inverse(rotation) * (position - this->position);
    }

    void TransformPointsPlace(std::vector<float3>& points){
        for(int i = 0; i < points.size(); i++){
            points[i] = TransformPoint(points[i]);
        }

    }

    std::vector<float3> TransformPoints(const std::vector<float3>& points){
        std::vector<float3> result(points.size(), float3::Zero);

        for(int i = 0; i < points.size(); i++){
            result[i] = TransformPoint(points[i]);
        }

        return result;
    }

    aabb BoundingAABB(){
        std::vector<obb> widgetObbs = WidgetOBBs();

        aabb transformBound = aabb::Inverted;

        if(widgetObbs.empty()){
            transformBound = aabb(getPosition() - float3::One / 2, getPosition() + float3::One / 2);
        }else{
            for(const obb& ob : widgetObbs){
                transformBound.GrowToFit(ob.BoundAABB());
            }
        }

        return transformBound;
    }

    std::vector<obb> WidgetOBBs(){
        std::vector<obb> allObbs;

        std::vector<std::unique_ptr<BaseWidget>>& transformWidgets = getWidgets();

        for(std::unique_ptr<BaseWidget>& widget : transformWidgets){
            std::vector<obb> widgetBounds = widget->onGetBoundingBoxes();
                    
            for(obb& widgetObb : widgetBounds){
                allObbs.push_back(widgetObb);
            }
        }

        return allObbs;
    }

private:
    Transform* parent = nullptr;
    std::vector<Transform*> children;
    std::vector<std::unique_ptr<BaseWidget>> widgets;
    std::vector<BaseWidget*> widgetsToRemove;
    

protected:
    float3 position;
    quaternion rotation;
    float3 scale;
    bool traceSelected;
};