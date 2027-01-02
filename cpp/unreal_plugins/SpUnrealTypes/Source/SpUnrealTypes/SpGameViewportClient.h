//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Components/SceneCaptureComponent.h> // FEngineShowFlagsSetting
#include <Containers/Array.h>                 // TArray
#include <Engine/GameViewportClient.h>        // UGameViewportClient
#include <Kismet/BlueprintFunctionLibrary.h>
#include <Math/Vector2D.h>                    // FVector2D
#include <UObject/ObjectMacros.h>             // GENERATED_BODY, UCLASS, UFUNCTION

#include "SpCore/Assert.h"
#include "SpCore/Unreal.h"

#include "SpGameViewportClient.generated.h"

UCLASS()
class USpGameViewportClient : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static void GetViewportSize(UGameViewportClient* GameViewportClient, FVector2D& ViewportSize)
    {
        SP_ASSERT(GameViewportClient);
        GameViewportClient->GetViewportSize(ViewportSize);
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static bool GetDisableWorldRendering(UGameViewportClient* GameViewportClient)
    {
        SP_ASSERT(GameViewportClient);
        return GameViewportClient->bDisableWorldRendering;
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static void SetDisableWorldRendering(UGameViewportClient* GameViewportClient, bool bDisableWorldRendering)
    {
        SP_ASSERT(GameViewportClient);
        GameViewportClient->bDisableWorldRendering = bDisableWorldRendering;
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static TArray<FEngineShowFlagsSetting> GetEngineShowFlags(UGameViewportClient* GameViewportClient)
    {
        SP_ASSERT(GameViewportClient);
        return Unreal::getEngineShowFlagsSettings(GameViewportClient->EngineShowFlags);
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static void SetEngineShowFlags(UGameViewportClient* GameViewportClient, const TArray<FEngineShowFlagsSetting>& EngineShowFlagsSettings)
    {
        SP_ASSERT(GameViewportClient);
        Unreal::setEngineShowFlags(GameViewportClient->EngineShowFlags, EngineShowFlagsSettings);
    }
};
