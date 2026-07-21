#pragma once

#include "app.h"
#include "window.h"

class MenuWindow : public Window{

public:
    MenuWindow(Application* app) : Window(app){
        
    }

    int onUpdate(float deltaTime) override{
        return 0;
    };

};