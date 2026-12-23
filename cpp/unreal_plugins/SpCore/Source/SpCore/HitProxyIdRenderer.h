//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

class FSceneInterface;
class USceneCaptureComponent2D;

class HitProxyIdRenderer
{
public:
    HitProxyIdRenderer() = delete;
    ~HitProxyIdRenderer() = delete;

    #if WITH_EDITOR // defined in an auto-generated header
        static void renderHitProxies(
            USceneCaptureComponent2D* scene_capture_component,
            FSceneInterface* scene);
    #endif
};
