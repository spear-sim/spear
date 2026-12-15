//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Containers/Array.h>        // TArray
#include <Containers/UnrealString.h> // FString
#include <Editor.h>                  // GEditor
#include <Kismet/BlueprintFunctionLibrary.h>
#include <LevelEditorViewport.h>     // FLevelEditorViewportClient, GCurrentLevelEditingViewportClient
#include <Math/IntPoint.h>           // FIntPoint
#include <Math/Rotator.h>            // FRotator
#include <Math/Vector.h>             // FVector
#include <UObject/ObjectMacros.h>    // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY, USTRUCT
#include <UnrealClient.h>            // FViewport, FViewportClient

#include "SpCore/Assert.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"

#include "SpEditorEngine.generated.h"

USTRUCT(BlueprintType)
struct FSpLevelViewportClientDesc
{
    GENERATED_BODY()

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString Ptr;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    bool bIsPerspective = false;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FVector CameraLocation = FVector::ZeroVector;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FRotator CameraRotation = FRotator::ZeroRotator;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    float ViewFOV = 0.0f;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    float FOVAngle = 0.0f;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    float AspectRatio = 0.0f;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    float OrthoZoom = 0.0f;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    float OrthoUnitsPerPixel = 0.0f;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FIntPoint ViewportSize = FIntPoint::ZeroValue;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    bool bIsActive = false;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    bool bIsCurrentLevelEditing = false;
};

UCLASS()
class USpEditorEngine : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static TArray<FSpLevelViewportClientDesc> GetLevelViewportClientDescs()
    {
        SP_ASSERT(GEditor);

        FViewport* active_viewport = GEditor->GetActiveViewport();
        FViewportClient* active_viewport_client;
        if (active_viewport) {
            active_viewport_client = active_viewport->GetClient();
        } else {
            active_viewport_client = nullptr;
        }

        TArray<FSpLevelViewportClientDesc> level_viewport_client_descs;
        for (auto level_editor_viewport_client : GEditor->GetLevelViewportClients()) {
            SP_ASSERT(level_editor_viewport_client);
            SP_ASSERT(level_editor_viewport_client->Viewport);

            FIntPoint viewport_size = level_editor_viewport_client->Viewport->GetSizeXY();

            // FEditorViewportClient::GetOrthoUnitsPerPixel(...) divides by the viewport width, which is 0 for
            // viewports that aren't visible, so we leave OrthoUnitsPerPixel at its default value in this case to
            // avoid returning a NaN, which can't be represented in JSON.
            float ortho_units_per_pixel;
            if (viewport_size.X > 0) {
                ortho_units_per_pixel = level_editor_viewport_client->GetOrthoUnitsPerPixel(level_editor_viewport_client->Viewport);
            } else {
                ortho_units_per_pixel = 0.0f;
            }

            FSpLevelViewportClientDesc desc;
            desc.Ptr                    = Unreal::toFString(Std::toStringFromPtr(level_editor_viewport_client));
            desc.bIsPerspective         = level_editor_viewport_client->IsPerspective();
            desc.CameraLocation         = level_editor_viewport_client->GetViewLocation();
            desc.CameraRotation         = level_editor_viewport_client->GetViewRotation();
            desc.ViewFOV                = level_editor_viewport_client->ViewFOV;
            desc.FOVAngle               = level_editor_viewport_client->FOVAngle;
            desc.AspectRatio            = level_editor_viewport_client->AspectRatio;
            desc.OrthoZoom              = level_editor_viewport_client->GetOrthoZoom();
            desc.OrthoUnitsPerPixel     = ortho_units_per_pixel;
            desc.ViewportSize           = viewport_size;
            desc.bIsActive              = level_editor_viewport_client == active_viewport_client;
            desc.bIsCurrentLevelEditing = level_editor_viewport_client == GCurrentLevelEditingViewportClient;
            level_viewport_client_descs.Add(desc);
        }

        return level_viewport_client_descs;
    }
};
