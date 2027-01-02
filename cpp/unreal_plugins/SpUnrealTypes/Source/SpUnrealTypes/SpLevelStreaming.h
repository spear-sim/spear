//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Containers/UnrealString.h> // FString
#include <Engine/Level.h>
#include <Engine/LevelStreaming.h>
#include <Kismet/BlueprintFunctionLibrary.h>
#include <UObject/ObjectMacros.h>    // GENERATED_BODY, UCLASS, UFUNCTION
#include <UObject/Package.h>

#include "SpCore/Assert.h"

#include "SpLevelStreaming.generated.h"

UCLASS()
class USpLevelStreaming : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static bool IsStreamingStatePending(ULevelStreaming* LevelStreaming)
    {
        SP_ASSERT(LevelStreaming);
        return LevelStreaming->IsStreamingStatePending();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static bool ShouldBeLoaded(ULevelStreaming* LevelStreaming)
    {
        SP_ASSERT(LevelStreaming);
        return LevelStreaming->ShouldBeLoaded();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static bool ShouldBeVisible(ULevelStreaming* LevelStreaming)
    {
        SP_ASSERT(LevelStreaming);
        return LevelStreaming->ShouldBeVisible();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static bool IsLevelLoaded(ULevelStreaming* LevelStreaming)
    {
        SP_ASSERT(LevelStreaming);
        return LevelStreaming->IsLevelLoaded();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static bool IsLevelVisible(ULevelStreaming* LevelStreaming)
    {
        SP_ASSERT(LevelStreaming);
        return LevelStreaming->IsLevelVisible();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static FString GetWorldAssetPackageName(ULevelStreaming* LevelStreaming)
    {
        SP_ASSERT(LevelStreaming);
        return LevelStreaming->GetWorldAssetPackageName();
    }

    // Returns an empty string if the level isn't loaded.
    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static FString GetLoadedLevelPackageName(ULevelStreaming* LevelStreaming)
    {
        SP_ASSERT(LevelStreaming);
        ULevel* level = LevelStreaming->GetLoadedLevel();
        if (!level) {
            return FString();
        }
        return level->GetPackage()->GetName();
    }
};
