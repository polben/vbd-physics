#include "app.h"

#include <iostream>

int main()
{
    Application app;
    
    app.init();
    
    bool runTests = true;
    bool runApp = true;

    if(runTests){
        if(!app.test())
        { 
            std::cout  << "tests FAIL\n"; 
        }else{
            std::cout  << "tests PASS\n"; 
        };
    }

    if(runApp){
        app.run();
    }

    std::cout << "Closing VBD app" << std::endl;
    return 0;
}