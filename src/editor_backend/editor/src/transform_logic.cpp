#include "position_widget.h"
#include "transform.h"



#include <iostream>

Transform::Transform(Transform* parent)
    : parent(parent),
        position(float3::Zero),
        rotation(quaternion::Identity),
        scale(float3::One)
{
    addWidget<PositionWidget>(float3::X);
    addWidget<PositionWidget>(float3::Y);
    addWidget<PositionWidget>(float3::Z);
    //addWidget<RotateWidget>(0,1);
    //addWidget<RotateWidget>(1,1);
    //addWidget<RotateWidget>(2,1);
}

void Transform::RemoveWidget(BaseWidget* widget){
    widgetsToRemove.push_back(widget);
}

void Transform::RemovePendingWidgets(){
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