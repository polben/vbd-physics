#include "directional_drag.h"
#pragma "once"

#include "base_interaction.h"

class FemWidget;


class FemInteraction : public BaseInteraction{
public:
    explicit FemInteraction(FemWidget*  femWidget);
    ~FemInteraction(){
        
    }



    void update(UserInput* input) override;


private:
    FemWidget* femWidget;
    DirectionalDrag directionalDrag;

    float3 scale = float3::One;
};