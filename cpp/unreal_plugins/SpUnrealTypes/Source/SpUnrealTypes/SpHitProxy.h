//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Components/InstancedStaticMeshComponent.h> // HInstancedStaticMeshInstance
#include <Components/PrimitiveComponent.h>
#include <Containers/Array.h>
#include <Containers/SparseArray.h>
#include <Containers/UnrealString.h>                 // FString
#include <EngineUtils.h>                             // HActor
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>                            // int32
#include <HitProxies.h>                              // HHitProxy
#include <Kismet/BlueprintFunctionLibrary.h>
#include <Materials/MaterialInterface.h>
#include <RenderingThread.h>                         // FlushRenderingCommands
#include <UObject/ObjectMacros.h>                    // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY

#include "SpCore/Assert.h"
#include "SpCore/Unreal.h"

#include "SpUnrealTypes/SpSegmentationIdDesc.h"

#include "SpHitProxy.generated.h"

// defined in Engine/Source/Runtime/Engine/Private/HitProxies.cpp, but not declared in any public header
ENGINE_API extern const TSparseArray<HHitProxy*>& GetAllHitProxies();

//
// FSpHitProxyDesc is the UE-friendly representation of an HHitProxy, returned by USpHitProxy::GetSegmentationIdDescs().
// HitProxyType is the name of the HHitProxy type (e.g., HActor, HTranslucentActor, HInstancedStaticMeshInstance,
// or one of the many editor-specific types). Only HActor and HInstancedStaticMeshInstance hit proxies (and their
// derived types) are resolved to components, materials, and actors.
//

USTRUCT(BlueprintType)
struct FSpHitProxyDesc : public FSpSegmentationIdDesc
{
    GENERATED_BODY()
public:
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString HitProxyType;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    int32 SectionIndex = -1;
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    int32 MaterialIndex = -1;
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    int32 InstanceIndex = -1;
};

//
// USpHitProxy exposes Unreal's global hit proxy array to Python, so the IDs in a hit proxy image rendered by a
// USpSceneCaptureComponent2D (i.e., with the HitProxies show flag enabled) can be mapped back to actors, components,
// and materials. Hit proxies are only allocated when running in the editor (including PIE), see FScene::RequiresHitProxies()
// in Engine/Source/Runtime/Renderer/Private/RendererScene.cpp. A hit proxy ID is only valid while the corresponding
// HHitProxy exists, and Unreal reallocates a primitive's hit proxies whenever its render state is recreated (e.g., after
// a mesh or material change), so a hit proxy image should be decoded before any such changes. Used by HitProxyService
// (python/spear/services/hit_proxy_service.py).
//

UCLASS()
class USpHitProxy : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static TArray<FSpHitProxyDesc> GetSegmentationIdDescs(bool bIncludeDebugInfo = false)
    {
        TArray<FSpHitProxyDesc> hit_proxy_descs;

        // Explicitly add an empty desc at index 0 to represent the background. The hit proxy pass clears to white,
        // which decodes to INDEX_NONE (see FHitProxyId::FHitProxyId(FColor) in Engine/Source/Runtime/Engine/Private/HitProxies.cpp),
        // so we use INDEX_NONE as the background desc's ID. This ID can't collide with any hit proxy ID, and is always
        // sorted first.
        FSpHitProxyDesc background_hit_proxy_desc;
        background_hit_proxy_desc.ProxyId = INDEX_NONE;
        hit_proxy_descs.Add(background_hit_proxy_desc);

        // Hit proxies can be destroyed on the render thread (e.g., when a primitive's scene proxy is destroyed), so
        // we flush rendering commands before iterating over the global hit proxy array.
        FlushRenderingCommands();

        const TSparseArray<HHitProxy*>& hit_proxies = GetAllHitProxies();
        for (auto itr = hit_proxies.CreateConstIterator(); itr; ++itr) {
            HHitProxy* hit_proxy = *itr;
            SP_ASSERT(hit_proxy);

            FSpHitProxyDesc hit_proxy_desc;
            hit_proxy_desc.ProxyId      = itr.GetIndex();
            hit_proxy_desc.HitProxyType = hit_proxy->GetType()->GetName();

            const UPrimitiveComponent* component = nullptr;
            AActor* actor = nullptr;

            if (HActor* actor_hit_proxy = HitProxyCast<HActor>(hit_proxy)) {
                component                    = actor_hit_proxy->PrimComponent;
                actor                        = actor_hit_proxy->Actor;
                hit_proxy_desc.SectionIndex  = actor_hit_proxy->SectionIndex;
                hit_proxy_desc.MaterialIndex = actor_hit_proxy->MaterialIndex;
            } else if (HInstancedStaticMeshInstance* instance_hit_proxy = HitProxyCast<HInstancedStaticMeshInstance>(hit_proxy)) {
                component = instance_hit_proxy->Component;
                if (component) {
                    actor = component->GetOwner();
                }
                hit_proxy_desc.InstanceIndex = instance_hit_proxy->InstanceIndex;
            }

            if (Unreal::isValid(component)) {
                hit_proxy_desc.bIsValid = true;
                hit_proxy_desc.setComponent(component, bIncludeDebugInfo);

                if (hit_proxy_desc.MaterialIndex >= 0) {
                    UMaterialInterface* material = component->GetMaterial(hit_proxy_desc.MaterialIndex);
                    if (Unreal::isValid(material)) {
                        hit_proxy_desc.setMaterial(material, bIncludeDebugInfo);
                    }
                }
            }

            if (Unreal::isValid(actor)) {
                hit_proxy_desc.setActor(actor, bIncludeDebugInfo);
            }

            hit_proxy_descs.Add(hit_proxy_desc);
        }

        return hit_proxy_descs;
    }
};
