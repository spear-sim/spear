//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Containers/UnrealString.h> // FString
#include <HAL/Platform.h>            // int64, SPCORE_API
#include <UObject/ObjectMacros.h>    // GENERATED_BODY, UPROPERTY, USTRUCT

#include "SpProxyIdDesc.generated.h"

class AActor;
class UActorComponent;
class UMaterialInterface;

//
// FSpProxyIdDesc describes the component, material, and actor corresponding to an ID in a proxy ID image. It is
// returned by ASpProxyMeshComponentManager::GetSpProxyIdDescs(), and is the base struct for FSpHitProxyIdDesc, which is
// returned by USpHitProxy::GetHitProxyIdDescs().
//

USTRUCT(BlueprintType)
struct SPCORE_API FSpProxyIdDesc
{
    GENERATED_BODY()
public:
    void setComponent(const UActorComponent* component, bool include_debug_info);
    void setMaterial(const UMaterialInterface* material, bool include_debug_info);
    void setActor(const AActor* actor, bool include_debug_info);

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
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    bool bHasProxyGeometry = false; // only set by ASpProxyMeshComponentManager::GetSpProxyIdDescs(...)
};
