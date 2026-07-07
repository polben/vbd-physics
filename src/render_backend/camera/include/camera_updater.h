#pragma once

#include "editor/input.h"

class Camera;

class CameraUpdater{
public:
    CameraUpdater(Camera* camera);
    virtual void updateCamera(const Input& input) = 0;

protected:
    Camera* getCamera(){
        return targetCamera;
    }
private:
    Camera* targetCamera;
};