#pragma once

#include "window.h"

class MenuWindow : public Window{

public:
    MenuWindow();

    void onTerminate() override;
    void onUpdate(float deltaTime) override;
    void onRender() override;
    void onCameraChange() override;

};