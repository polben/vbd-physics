#pragma once

#include "graphics_data.h"
#include "scalars_math.h"
#include <map>
#include <memory>
#include <vector>
#include "user_input.h"

#include "base_widget.h"

#include <algorithm>
#include <iostream>

class Transform {
public:
    explicit Transform(Transform* parent = nullptr);

    virtual ~Transform() = default;


    template <typename T, typename... Args>
    BaseWidget* addWidget(Args&&... args) {
        widgets.push_back(std::make_unique<T>(this, std::forward<Args>(args)...));

        std::unique_ptr<BaseWidget>& createdWidget = widgets.back();

        int widgetPrecedence = createdWidget->GetPrecedence();

        if(precedenceGroups.find(widgetPrecedence) == precedenceGroups.end()){
            precedenceGroups.emplace(widgetPrecedence, std::vector<BaseWidget*>());
            precedenceGroups[widgetPrecedence].push_back(createdWidget.get());
        }else{
            precedenceGroups[widgetPrecedence].push_back(createdWidget.get());
        }

        return createdWidget.get();
    }


    void RemoveWidget(BaseWidget* widget){
        widgetsToRemove.push_back(widget);
    }

    void RemovePendingWidgets(){
        for (BaseWidget* target : widgetsToRemove)
        {
            const auto it = std::find_if(
                widgets.begin(),
                widgets.end(),
                [target](const std::unique_ptr<BaseWidget>& widget)
                {
                    return widget.get() == target;
                }
            );

            if (it == widgets.end())
            {
                std::cerr
                    << "Widget marked for removal was not found: "
                    << static_cast<void*>(target)
                    << '\n';

                continue;
            }


            // remove from precedence
            int widgetPrecedence = target->GetPrecedence();

            auto groupIt = precedenceGroups.find(widgetPrecedence);

            if(groupIt != precedenceGroups.end()){

                
                std::vector<BaseWidget*>& group = groupIt->second;

                if(group.empty()){
                    std::cerr << "no precedence groups such as this widget" << std::endl;
                    continue;
                }

                auto it = std::find(group.begin(), group.end(), target);
                if (it != group.end())
                {
                    group.erase(it);
                }else{
                    std::cerr << "widget not found in its precedence group" << std::endl;
                }

                
            }else{
                std::cerr << "precedence group of widget not found" << std::endl;
                continue;
            }

            widgets.erase(it);

        }

        widgetsToRemove.clear();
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


    GraphicsData drawWidgets( UserInput* input, int precedence, bool showBoundingBoxes = false){

        GraphicsData drawData;

        for(int i = widgets.size() - 1; i >= 0; i--){
            if(widgets[i]->GetPrecedence() == precedence){
                drawData.Add(widgets[i]->getRenderData(showBoundingBoxes, input->deltaTime));
            }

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

    void SetPrecedence(int newPrecedence, int* oldPrecedence = nullptr){
        if(oldPrecedence){
            *oldPrecedence = currentPrecedence;
        }

        currentPrecedence = newPrecedence;
    }

    int GetPrecedence(){
        return currentPrecedence;
    }

    int GetMaxPrecedence(){
        int maxPrecedence = 0;
        for(auto [precedence, widgets] : precedenceGroups){
            maxPrecedence = std::max(maxPrecedence, precedence);
        }

        return maxPrecedence;
    }

private:
    Transform* parent = nullptr;
    std::vector<Transform*> children;
    std::vector<std::unique_ptr<BaseWidget>> widgets;
    std::vector<BaseWidget*> widgetsToRemove;
    std::map<int, std::vector<BaseWidget*>> precedenceGroups;

protected:
    float3 position;
    quaternion rotation;
    float3 scale;
    bool traceSelected;
    int currentPrecedence = 0;
};