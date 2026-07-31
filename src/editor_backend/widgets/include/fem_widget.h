#pragma once

#include "fem_data.h"
#include "graphics_data.h"
#include "base_widget.h"
#include "mesh_widget.h"
#include "transform.h"

#include <memory>
#include <vector>


class FemInteraction;


class FemWidget : public BaseWidget{



public:
    FemWidget(Transform* transform, int precedence, FemData* initialData = nullptr);
    // ~FemWidget() = default;, wont compile
    ~FemWidget();
    FemWidget(Transform* transform, MeshWidget* meshWidget);    

    void SetData(const FemData& newData);
    FemData GetPhysicsData() override;
    
public: // overrides
    std::vector<obb> GetOBBs() override;
    GraphicsData onGetRenderData(UserInput* input) override;
    std::unique_ptr<BaseInteraction> createInteraction() override;
    
protected:


private:

    FemData data;
    MeshWidget* meshWidget;
};