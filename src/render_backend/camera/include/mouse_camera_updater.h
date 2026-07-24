#pragma once


#include "camera_updater.h"


class MouseCameraUpdater : public CameraUpdater{

public:
    explicit MouseCameraUpdater(Camera* camera);

    void updateCamera(const UserInput* input) override;


};