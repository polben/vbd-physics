#include "app.h"

#include <iostream>

int main()
{
    Application app;
    
    app.init();
    
    app.run();

    std::cout << "Closing VBD app" << std::endl;
    return 0;
}