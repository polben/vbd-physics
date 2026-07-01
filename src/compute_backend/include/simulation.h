#pragma once



#include "compute_buffer_manager.h"
#include "compute_shader.h"
#include "opengl_context.h"



class Simulation : public OpenglContext {

private:
    std::unique_ptr<ComputeShader> gravityShader;

public:

    // possible to set uniforms of complex struct types
    // find a way to be able to include boilerplate
    // accessors and operators on structs
    

    Simulation() : OpenglContext(), bufferManager(this){
        


    }


private:
    ComputeBufferManager bufferManager;


};