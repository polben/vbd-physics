#pragma once

#include "window.h"

class MenuWindow : public Window{

public:
    MenuWindow();

    void onTerminate() override {

    }
    int onUpdate(float deltaTime) override{
        return 0;
    };

};