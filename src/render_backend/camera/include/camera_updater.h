#pragma once

#include "user_input.h"

class Camera;

class CameraUpdater{
public:
    CameraUpdater(Camera* camera);
    virtual void updateCamera(const UserInput* input) = 0;

protected:
    Camera* getCamera(){
        return targetCamera;
    }
private:
    Camera* targetCamera;
};