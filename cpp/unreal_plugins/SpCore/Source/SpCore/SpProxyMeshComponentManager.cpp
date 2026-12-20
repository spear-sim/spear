//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpProxyMeshComponentManager.h"

#include <Components/SceneComponent.h>
#include <Containers/Array.h>
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>                // int32, int64
#include <Materials/MaterialInterface.h>
#include <Math/Color.h>                  // FLinearColor

#include "SpCore/Assert.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/SpProxyComponentManager.h"
#include "SpCore/SpProxyIdDesc.h"
#include "SpCore/Unreal.h"

//
// ASpProxyMeshComponentManager
//

void ASpProxyMeshComponentManager::Tick(float delta_time)
{
    ASpProxyComponentManager::Tick(delta_time);

    // only need to update these variables for debugging in the editor
    #if WITH_EDITOR // defined in an auto-generated header
        if (IsInitialized() && bUpdateDebugInfoEveryTick) {
            UnregisterDelayFrames = GetUnregisterDelayFrames();
            bUsePerInstanceIds = GetUsePerInstanceIds();
            ProxyIdDescs = GetSpProxyIdDescs();
        }
    #endif
}

TArray<FSpProxyIdDesc> ASpProxyMeshComponentManager::GetSpProxyIdDescs(bool bIncludeDebugInfo) const
{
    SP_ASSERT(IsInitialized());

    TArray<FSpProxyIdDesc> proxy_id_descs;

    // explicitly add empty desc at index 0
    proxy_id_descs.Add(FSpProxyIdDesc());

    for (auto& [id, desc] : getProxyComponentManager()->getProxyIdDescs()) {
        FSpProxyIdDesc proxy_id_desc;
        proxy_id_desc.ProxyId    = id;
        proxy_id_desc.InstanceId = desc.instance_id_;
        proxy_id_desc.bIsValid   = desc.is_valid_;

        // It is possible for desc.is_valid_ to be true, but for Unreal::toPtr(desc.non_proxy_component_) or
        // Unreal::toPtr(desc.non_proxy_material_) to return nullptr, e.g., if an actor gets destroyed after
        // SpProxyComponentManager has ticked, but before this function is called.

        if (desc.is_valid_) {
            USceneComponent* component = Unreal::toPtr(desc.non_proxy_component_);
            if (component) {
                proxy_id_desc.setComponent(component, bIncludeDebugInfo);
                proxy_id_desc.setActor(component->GetOwner(), bIncludeDebugInfo);
            }

            UMaterialInterface* material = Unreal::toPtr(desc.non_proxy_material_);
            if (material) {
                proxy_id_desc.setMaterial(material, bIncludeDebugInfo);
            }
        }

        proxy_id_descs.Add(proxy_id_desc);
    }

    return proxy_id_descs;
}

TArray<AActor*> ASpProxyMeshComponentManager::GetAllowedActors() const
{
    SP_ASSERT(IsInitialized());
    return Unreal::toTArray(getProxyComponentManager()->getAllowedActors());
}

void ASpProxyMeshComponentManager::SetAllowedActors(const TArray<AActor*>& AllowedActors)
{
    SP_ASSERT(IsInitialized());
    getProxyComponentManager()->setAllowedActors(Unreal::toStdVector(AllowedActors));
}

TArray<USceneComponent*> ASpProxyMeshComponentManager::GetAllowedComponents() const
{
    SP_ASSERT(IsInitialized());
    return Unreal::toTArray(getProxyComponentManager()->getAllowedComponents());
}

void ASpProxyMeshComponentManager::SetAllowedComponents(const TArray<USceneComponent*>& AllowedComponents)
{
    SP_ASSERT(IsInitialized());
    getProxyComponentManager()->setAllowedComponents(Unreal::toStdVector(AllowedComponents));
}

TArray<AActor*> ASpProxyMeshComponentManager::GetIgnoredActors() const
{
    SP_ASSERT(IsInitialized());
    return Unreal::toTArray(getProxyComponentManager()->getIgnoredActors());
}

void ASpProxyMeshComponentManager::SetIgnoredActors(const TArray<AActor*>& IgnoredActors)
{
    SP_ASSERT(IsInitialized());
    getProxyComponentManager()->setIgnoredActors(Unreal::toStdVector(IgnoredActors));
}

TArray<USceneComponent*> ASpProxyMeshComponentManager::GetIgnoredComponents() const
{
    SP_ASSERT(IsInitialized());
    return Unreal::toTArray(getProxyComponentManager()->getIgnoredComponents());
}

void ASpProxyMeshComponentManager::SetIgnoredComponents(const TArray<USceneComponent*>& IgnoredComponents)
{
    SP_ASSERT(IsInitialized());
    getProxyComponentManager()->setIgnoredComponents(Unreal::toStdVector(IgnoredComponents));
}

int32 ASpProxyMeshComponentManager::GetUnregisterDelayFrames() const
{
    SP_ASSERT(IsInitialized());
    return getProxyComponentManager()->getUnregisterDelayFrames();
}

void ASpProxyMeshComponentManager::SetUnregisterDelayFrames(int32 InUnregisterDelayFrames)
{
    SP_ASSERT(IsInitialized());
    getProxyComponentManager()->setUnregisterDelayFrames(InUnregisterDelayFrames);
}

bool ASpProxyMeshComponentManager::GetUsePerInstanceIds() const
{
    SP_ASSERT(IsInitialized());
    return getProxyComponentManager()->getUsePerInstanceIds();
}

void ASpProxyMeshComponentManager::SetUsePerInstanceIds(bool bInUsePerInstanceIds)
{
    SP_ASSERT(IsInitialized());
    getProxyComponentManager()->setUsePerInstanceIds(bInUsePerInstanceIds);
}

FLinearColor ASpProxyMeshComponentManager::GetReservedIdAsLinearColor()
{
    return ProxyMeshComponentManager::getReservedIdAsLinearColor();
}

int64 ASpProxyMeshComponentManager::GetReservedId()
{
    return ProxyMeshComponentManager::getReservedId();
}

void ASpProxyMeshComponentManager::initializeImpl()
{
    ASpProxyComponentManager::initializeImpl();
}

void ASpProxyMeshComponentManager::terminateImpl()
{
    #if WITH_EDITOR // defined in an auto-generated header
        UnregisterDelayFrames = -1;
        bUsePerInstanceIds = false;
        ProxyIdDescs.Empty();
    #endif

    ASpProxyComponentManager::terminateImpl();
}

//
// ASpProxyIdsVisualizerComponentManager
//

ASpProxyIdsVisualizerComponentManager::ASpProxyIdsVisualizerComponentManager()
{
    // ASpProxyIdsVisualizerComponentManager is intended for debugging in the editor, so keep debug info up to date by default.
    bUpdateDebugInfoEveryTick = true;
}
