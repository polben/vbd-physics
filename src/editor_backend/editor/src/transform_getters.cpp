#include "transform.h"



std::vector<obb> Transform::GetOBBs(){
    std::vector<obb> allObbs;

    std::vector<std::unique_ptr<BaseWidget>>& transformWidgets = getWidgets();

    for(std::unique_ptr<BaseWidget>& widget : transformWidgets){
        std::vector<obb> widgetBounds = widget->GetOBBs();
                
        for(obb& widgetObb : widgetBounds){
            allObbs.push_back(widgetObb);
        }
    }

    return allObbs;
}

void Transform::SetPrecedence(int newPrecedence, int* oldPrecedence){
    if(oldPrecedence){
        *oldPrecedence = currentPrecedence;
    }

    currentPrecedence = newPrecedence;
}

int Transform::GetPrecedence(){
    return currentPrecedence;
}

int Transform::GetMaxPrecedence(){
    int maxPrecedence = 0;
    for(auto [precedence, widgets] : precedenceGroups){
        maxPrecedence = std::max(maxPrecedence, precedence);
    }

    return maxPrecedence;
}

Transform* Transform::getParent() const {
    return parent;
}


std::vector<Transform*> Transform::getChildren(){
    return children;
}


std::vector<std::unique_ptr<BaseWidget>>& Transform::getWidgets(){
    return widgets;
}

std::vector<BaseWidget*>& Transform::getWidgetsToRemove(){
    return widgetsToRemove;
}

float3 Transform::getPosition() const{
    return position;
}

quaternion Transform::getRotation(){
    return rotation;
}

void Transform::setPosition(float3 position){
    this->position = position;
}

void Transform::setRotation(quaternion rotation){
    this->rotation = rotation;
}

float3 Transform::TransformPoint(float3 position) const{
    return rotation * position + this->position;
}

float3 Transform::InverseTransformPoint(float3 position) const{
    return quaternion::inverse(rotation) * (position - this->position);
}

float3 Transform::TransformDirection(float3 dir) const{
    return rotation * dir;
}

float3 Transform::InverseTransformDirection(float3 dir) const{
    return quaternion::inverse(rotation) * dir;
}

void Transform::TransformPointsPlace(std::vector<float3>& points){
    for(int i = 0; i < points.size(); i++){
        points[i] = TransformPoint(points[i]);
    }

}

std::vector<float3> Transform::TransformPoints(const std::vector<float3>& points){
    std::vector<float3> result(points.size(), float3::Zero);

    for(int i = 0; i < points.size(); i++){
        result[i] = TransformPoint(points[i]);
    }

    return result;
}