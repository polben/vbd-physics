#include "app.h"

#include <iostream>

int main()
{
    //setenv("__NV_PRIME_RENDER_OFFLOAD", "1", 1);
    //setenv("__GLX_VENDOR_LIBRARY_NAME", "nvidia", 1);

    Application app;
    
    app.run();

    std::cout << "Closing VBD app" << std::endl;
    return 0;
}