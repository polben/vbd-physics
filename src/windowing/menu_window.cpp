#include "menu_window.h"

#include "iostream"

MenuWindow::MenuWindow(){

}

void MenuWindow::onTerminate(){
    std::cout << "Main menu terminating" << std::endl;
}

int a = 0;
void MenuWindow::onUpdate(float deltaTime){
    std::cout << "Main menu updating" << std::endl;

}

void MenuWindow::onRender(){

}

void MenuWindow::onCameraChange(){

}