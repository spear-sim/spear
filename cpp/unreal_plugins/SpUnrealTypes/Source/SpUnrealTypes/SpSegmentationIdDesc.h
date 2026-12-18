//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Components/ActorComponent.h>
#include <Containers/UnrealString.h> // FString
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>            // int64
#include <Materials/MaterialInterface.h>
#include <UObject/ObjectMacros.h>    // GENERATED_BODY, UPROPERTY, USTRUCT

#include "SpCore/Assert.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

#include "SpSegmentationIdDesc.generated.h"

//
// FSpSegmentationIdDesc describes the component, material, and actor corresponding to an ID in a segmentation image.
// It is returned by ASpMeshProxyComponentManager::GetSegmentationIdDescs(), and is the base struct for FSpHitProxyDesc,
// which is returned by USpHitProxy::GetSegmentationIdDescs().
//

USTRUCT(BlueprintType)
struct FSpSegmentationIdDesc
{
    GENERATED_BODY()
public:
    void setComponent(const UActorComponent* component, bool include_debug_info)
    {
        SP_ASSERT(Unreal::isValid(component));
        Component           = Unreal::toFString(UnrealUtils::toStringFromPtr(component));
        ComponentStableName = Unreal::toFString(UnrealUtils::getStableName(component));
        ComponentUnrealName = Unreal::toFString(Unreal::getUnrealName(component));
        if (include_debug_info) {
            ComponentPropertiesString = Unreal::toFString(UnrealUtils::getObjectPropertiesAsString(component));
        }
    }

    void setMaterial(const UMaterialInterface* material, bool include_debug_info)
    {
        SP_ASSERT(Unreal::isValid(material));
        Material           = Unreal::toFString(UnrealUtils::toStringFromPtr(material));
        MaterialUnrealName = Unreal::toFString(Unreal::getUnrealName(material));
        if (include_debug_info) {
            MaterialPropertiesString = Unreal::toFString(UnrealUtils::getObjectPropertiesAsString(material));
        }
    }

    void setActor(const AActor* actor, bool include_debug_info)
    {
        SP_ASSERT(Unreal::isValid(actor));
        Actor               = Unreal::toFString(UnrealUtils::toStringFromPtr(actor));
        ActorStableName     = Unreal::toFString(UnrealUtils::getStableName(actor, false)); // include_unreal_id=false
        ActorUnrealIdString = Unreal::toFString(Unreal::getUnrealIdString(actor));
        if (include_debug_info) {
            ActorPropertiesString = Unreal::toFString(UnrealUtils::getObjectPropertiesAsString(actor));
        }
    }

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    int64 ProxyId = 0;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    int64 InstanceId = -1; // -1 for non-instanced components, or if per-instance IDs are disabled

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    bool bIsValid = false;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString Component = "0x0";
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString ComponentStableName;
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString ComponentUnrealName;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString Material = "0x0";
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString MaterialUnrealName;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString Actor = "0x0";
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString ActorStableName;
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString ActorUnrealIdString;

    // Optional debug info
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString ComponentPropertiesString = "{}";
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString MaterialPropertiesString = "{}";
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString ActorPropertiesString = "{}";
};
