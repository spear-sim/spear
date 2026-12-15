//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Components/SceneCaptureComponent.h> // FEngineShowFlagsSetting
#include <Containers/Array.h>                 // TArray
#include <Containers/UnrealString.h>          // FString
#include <Editor.h>                           // GEditor
#include <Kismet/BlueprintFunctionLibrary.h>
#include <LevelEditorViewport.h>              // FLevelEditorViewportClient
#include <UObject/ObjectMacros.h>             // GENERATED_BODY, UCLASS, UFUNCTION

#include "SpCore/Assert.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"

#include "SpLevelEditorViewportClient.generated.h"

// FLevelEditorViewportClient isn't a UObject, so we refer to a specific level editor viewport client using the Ptr
// string returned in FSpLevelViewportClientDesc by USpEditorEngine::GetLevelViewportClientDescs().

UCLASS()
class USpLevelEditorViewportClient : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static TArray<FEngineShowFlagsSetting> GetEngineShowFlags(const FString& LevelEditorViewportClient)
    {
        FLevelEditorViewportClient* level_editor_viewport_client = getLevelEditorViewportClient(LevelEditorViewportClient);
        return Unreal::getEngineShowFlagsSettings(level_editor_viewport_client->EngineShowFlags);
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static void SetEngineShowFlags(const FString& LevelEditorViewportClient, const TArray<FEngineShowFlagsSetting>& EngineShowFlagsSettings)
    {
        FLevelEditorViewportClient* level_editor_viewport_client = getLevelEditorViewportClient(LevelEditorViewportClient);
        Unreal::setEngineShowFlags(level_editor_viewport_client->EngineShowFlags, EngineShowFlagsSettings);
        level_editor_viewport_client->Invalidate(); // see FEditorViewportClient::HandleToggleShowFlag(...)
    }

private:
    static FLevelEditorViewportClient* getLevelEditorViewportClient(const FString& level_editor_viewport_client_string)
    {
        SP_ASSERT(GEditor);
        FLevelEditorViewportClient* level_editor_viewport_client = Std::toPtrFromString<FLevelEditorViewportClient>(Unreal::toStdString(level_editor_viewport_client_string));
        SP_ASSERT(GEditor->GetLevelViewportClients().Contains(level_editor_viewport_client));
        return level_editor_viewport_client;
    }
};
