#pragma "once"

#include "base_interaction.h"

class FemWidget;


class FemInteraction : public BaseInteraction{
public:
    explicit FemInteraction(FemWidget*  femWidget);
    ~FemInteraction(){
        
    }



    void onInteract(UserInput* input) override;


private:
    FemWidget* femWidget;

    float3 scale = float3::One;
};