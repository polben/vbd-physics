#pragma once

#include "graphics_data.h"
#include "scalars_math.h"
#include <map>
#include <memory>
#include <vector>
#include "tracable.h"
#include "user_input.h"

#include "base_widget.h"

class Transform : public Tracable{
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

    void RemoveWidget(BaseWidget* widget);
    void RemovePendingWidgets();

    
public: // Getters
    std::vector<obb> GetOBBs() final override;

    void SetPrecedence(int newPrecedence, int* oldPrecedence = nullptr);
    int GetPrecedence();
    int GetMaxPrecedence();
    Transform* getParent() const;
    std::vector<Transform*> getChildren();
    std::vector<std::unique_ptr<BaseWidget>>& getWidgets();
    std::vector<BaseWidget*>& getWidgetsToRemove();
    float3 getPosition() const;
    quaternion getRotation();
    void setPosition(float3 position);
    void setRotation(quaternion rotation);
    float3 TransformPoint(float3 position) const;
    float3 InverseTransformPoint(float3 position) const;
    float3 TransformDirection(float3 dir) const;
    float3 InverseTransformDirection(float3 dir) const;
    void TransformPointsPlace(std::vector<float3>& points);
    std::vector<float3> TransformPoints(const std::vector<float3>& points);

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