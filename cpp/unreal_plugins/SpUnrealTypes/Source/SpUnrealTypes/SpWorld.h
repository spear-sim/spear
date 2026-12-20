//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Containers/Array.h>
#include <Engine/World.h>
#include <Kismet/BlueprintFunctionLibrary.h>
#include <UObject/Object.h>
#include <UObject/ObjectMacros.h> // GENERATED_BODY, UCLASS, UFUNCTION

#include "SpCore/Unreal.h"

#include "SpUnrealTypes/SpRHIFeatureLevel.h"

#include "SpWorld.generated.h"

class UGameViewportClient;
class ULevelStreaming;

UCLASS()
class USpWorld : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    UFUNCTION(BlueprintCallable, Category="SPEAR", meta=(WorldContext="WorldContextObject"))
    static ESpRHIFeatureLevel GetFeatureLevel(UObject* WorldContextObject)
    {
        UWorld* world = Unreal::getWorld(WorldContextObject);
        return Unreal::getEnumValueAs<ESpRHIFeatureLevel>(world->GetFeatureLevel());
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR", meta=(WorldContext="WorldContextObject"))
    static UGameViewportClient* GetGameViewport(UObject* WorldContextObject)
    {
        UWorld* world = Unreal::getWorld(WorldContextObject);
        return world->GetGameViewport();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR", meta=(WorldContext="WorldContextObject"))
    static bool IsEditorWorld(UObject* WorldContextObject)
    {
        UWorld* world = Unreal::getWorld(WorldContextObject);
        return world->IsEditorWorld();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR", meta=(WorldContext="WorldContextObject"))
    static bool IsGameWorld(UObject* WorldContextObject)
    {
        UWorld* world = Unreal::getWorld(WorldContextObject);
        return world->IsGameWorld();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR", meta=(WorldContext="WorldContextObject"))
    static TArray<ULevelStreaming*> GetStreamingLevels(UObject* WorldContextObject)
    {
        UWorld* world = Unreal::getWorld(WorldContextObject);
        return world->GetStreamingLevels();
    }

    //
    // If the world is paused and bIsCameraMoveableWhenPaused is false, then the renderer freezes all temporal state
    // (e.g., temporal anti-aliasing jitter, temporal histories, and the frame index used to randomize stochastic
    // effects like soft shadows), see FSceneViewFamily::FSceneViewFamily(...) in Engine/Source/Runtime/Engine/Private/SceneView.cpp
    // and FSceneRenderer::PrepareViewStateForVisibility(...) in Engine/Source/Runtime/Renderer/Private/SceneVisibility.cpp.
    // Setting bIsCameraMoveableWhenPaused to true enables temporal accumulation while the world is paused.
    //

    UFUNCTION(BlueprintCallable, Category="SPEAR", meta=(WorldContext="WorldContextObject"))
    static bool GetIsCameraMoveableWhenPaused(UObject* WorldContextObject)
    {
        UWorld* world = Unreal::getWorld(WorldContextObject);
        return world->bIsCameraMoveableWhenPaused;
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR", meta=(WorldContext="WorldContextObject"))
    static void SetIsCameraMoveableWhenPaused(UObject* WorldContextObject, bool bIsCameraMoveableWhenPaused)
    {
        UWorld* world = Unreal::getWorld(WorldContextObject);
        world->bIsCameraMoveableWhenPaused = bIsCameraMoveableWhenPaused;
    }
};
