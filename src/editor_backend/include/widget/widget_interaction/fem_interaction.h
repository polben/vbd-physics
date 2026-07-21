#include "widget/widget_interaction/directional_drag.h"
#pragma "once"

#include "widget/widget_interaction/base_interaction.h"

class FemWidget;


class FemInteraction : public BaseInteraction{
public:
    explicit FemInteraction(FemWidget*  femWidget);
    ~FemInteraction(){
        
    }



    void update(Input& input) override;


private:
    FemWidget* femWidget;
    DirectionalDrag directionalDrag;

    float3 scale = float3::One;
};