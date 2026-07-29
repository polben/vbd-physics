#pragma once

#include "fem/fem_data.h"
#include "graphics_data.h"
#include "base_widget.h"

#include <memory>
#include <vector>


class FemInteraction;


class FemWidget : public BaseWidget{



public:
    FemWidget(Transform* transform, int precedence, FemData* initialData = nullptr);
    // ~FemWidget() = default;, wont compile
    ~FemWidget();
    

    void SetData(const FemData& newData);
    FemData GetPhysicsData() override;
    
public: // overrides
    std::vector<obb> GetOBBs() override;
    GraphicsData onGetRenderData(bool showBoundingBoxes) override;
    std::unique_ptr<BaseInteraction> createInteraction() override;
    
protected:


private:

    FemData data;

};