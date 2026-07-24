#pragma once

#include "camera_updater.h"
#include "user_input.h"

class FpsCameraUpdater : public CameraUpdater
{
public:
    explicit FpsCameraUpdater(Camera* camera);

    void updateCamera(const UserInput* input) override;
};