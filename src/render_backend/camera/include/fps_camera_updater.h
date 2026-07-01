#pragma once

#include "camera_updater.h"

class FpsCameraUpdater : public CameraUpdater
{
public:
    explicit FpsCameraUpdater(Camera* camera);

    void updateCamera(const Input& input) override;
};