//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Components/SceneComponent.h>
#include <Containers/Array.h>
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>         // int32, int64
#include <Materials/MaterialInterface.h>
#include <Math/Color.h>
#include <UObject/ObjectMacros.h> // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY

#include "SpCore/Assert.h"
#include "SpCore/MeshProxyComponentManager.h"
#include "SpCore/Unreal.h"

#include "SpUnrealTypes/SpProxyComponentManager.h"
#include "SpUnrealTypes/SpProxyIdDesc.h"

#include "SpMeshProxyComponentManager.generated.h"

class USceneComponent;

//
// ASpMeshProxyComponentManager is an abstract ASpProxyComponentManager that exposes a MeshProxyComponentManager's state
// (proxy ID descs, allow and ignore lists, unregister delay, per-instance IDs) to Python. Derived classes own a
// concrete MeshProxyComponentManager subclass and return it from getProxyComponentManager().
//

UCLASS(Abstract, ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class ASpMeshProxyComponentManager : public ASpProxyComponentManager
{
    GENERATED_BODY()

public:

    // AActor interface
    void Tick(float delta_time) override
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

    //
    // Public interface for Python users
    //

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<FSpProxyIdDesc> GetSpProxyIdDescs(bool bIncludeDebugInfo = false) const
    {
        SP_ASSERT(IsInitialized());

        TArray<FSpProxyIdDesc> proxy_id_descs;

        // explicitly add empty desc at index 0
        proxy_id_descs.Add(FSpProxyIdDesc());

        for (auto& [id, desc] : getProxyComponentManager()->getMeshProxyGeometryDescs()) {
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

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<AActor*> GetAllowedActors() const
    {
        SP_ASSERT(IsInitialized());
        return Unreal::toTArray(getProxyComponentManager()->getAllowedActors());
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetAllowedActors(const TArray<AActor*>& AllowedActors)
    {
        SP_ASSERT(IsInitialized());
        getProxyComponentManager()->setAllowedActors(Unreal::toStdVector(AllowedActors));
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<USceneComponent*> GetAllowedComponents() const
    {
        SP_ASSERT(IsInitialized());
        return Unreal::toTArray(getProxyComponentManager()->getAllowedComponents());
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetAllowedComponents(const TArray<USceneComponent*>& AllowedComponents)
    {
        SP_ASSERT(IsInitialized());
        getProxyComponentManager()->setAllowedComponents(Unreal::toStdVector(AllowedComponents));
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<AActor*> GetIgnoredActors() const
    {
        SP_ASSERT(IsInitialized());
        return Unreal::toTArray(getProxyComponentManager()->getIgnoredActors());
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetIgnoredActors(const TArray<AActor*>& IgnoredActors)
    {
        SP_ASSERT(IsInitialized());
        getProxyComponentManager()->setIgnoredActors(Unreal::toStdVector(IgnoredActors));
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<USceneComponent*> GetIgnoredComponents() const
    {
        SP_ASSERT(IsInitialized());
        return Unreal::toTArray(getProxyComponentManager()->getIgnoredComponents());
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetIgnoredComponents(const TArray<USceneComponent*>& IgnoredComponents)
    {
        SP_ASSERT(IsInitialized());
        getProxyComponentManager()->setIgnoredComponents(Unreal::toStdVector(IgnoredComponents));
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    int32 GetUnregisterDelayFrames() const
    {
        SP_ASSERT(IsInitialized());
        return getProxyComponentManager()->getUnregisterDelayFrames();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetUnregisterDelayFrames(int32 InUnregisterDelayFrames)
    {
        SP_ASSERT(IsInitialized());
        getProxyComponentManager()->setUnregisterDelayFrames(InUnregisterDelayFrames);
    }

    // Changes only affect proxy components that are created after the change, so call Rebuild() after calling SetUsePerInstanceIds(...).
    UFUNCTION(BlueprintCallable, Category="SPEAR")
    bool GetUsePerInstanceIds() const
    {
        SP_ASSERT(IsInitialized());
        return getProxyComponentManager()->getUsePerInstanceIds();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetUsePerInstanceIds(bool bInUsePerInstanceIds)
    {
        SP_ASSERT(IsInitialized());
        getProxyComponentManager()->setUsePerInstanceIds(bInUsePerInstanceIds);
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static FLinearColor GetReservedIdAsLinearColor()
    {
        return MeshProxyComponentManager::getReservedIdAsLinearColor();
    }

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static int64 GetReservedId()
    {
        return MeshProxyComponentManager::getReservedId();
    }

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool bUpdateDebugInfoEveryTick = false;

protected:

    //
    // ASpProxyComponentManager interface
    //

    void initializeImpl() override
    {
        ASpProxyComponentManager::initializeImpl();
    }

    void terminateImpl() override
    {
        #if WITH_EDITOR // defined in an auto-generated header
            UnregisterDelayFrames = -1;
            bUsePerInstanceIds = false;
            ProxyIdDescs.Empty();
        #endif

        ASpProxyComponentManager::terminateImpl();
    }

    MeshProxyComponentManager* getProxyComponentManager() override { SP_ASSERT(false); return nullptr; }
    const MeshProxyComponentManager* getProxyComponentManager() const override { SP_ASSERT(false); return nullptr; }

private:

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    int32 UnregisterDelayFrames = -1;

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    bool bUsePerInstanceIds = false;

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    TArray<FSpProxyIdDesc> ProxyIdDescs;

};

//
// ASpProxyIdsProxyComponentManager and ASpProxyIdsVisualizerProxyComponentManager choose a proxy strategy by owning an
// ProxyIdsMeshProxyComponentManager or a ProxyIdsVisualizerMeshProxyComponentManager, see MeshProxyComponentManager.h.
// ASpProxyIdsProxyComponentManager renders proxy components only in scene captures, and is used by SegmentationService
// (python/spear/services/segmentation_service.py). ASpProxyIdsVisualizerProxyComponentManager renders proxy components
// with random colors in the viewport, so users can inspect the segmentation in the editor.
//

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class ASpProxyIdsProxyComponentManager : public ASpMeshProxyComponentManager
{
    GENERATED_BODY()

protected:
    ProxyIdsMeshProxyComponentManager* getProxyComponentManager() override { return &proxy_ids_mesh_proxy_component_manager_; }
    const ProxyIdsMeshProxyComponentManager* getProxyComponentManager() const override { return &proxy_ids_mesh_proxy_component_manager_; }

private:
    ProxyIdsMeshProxyComponentManager proxy_ids_mesh_proxy_component_manager_ = ProxyIdsMeshProxyComponentManager(this);
};


UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class ASpProxyIdsVisualizerProxyComponentManager : public ASpMeshProxyComponentManager
{
    GENERATED_BODY()

public:
    ASpProxyIdsVisualizerProxyComponentManager()
    {
        // ASpProxyIdsVisualizerProxyComponentManager is intended for debugging in the editor, so keep debug info up to date by default.
        bUpdateDebugInfoEveryTick = true;
    }

protected:
    ProxyIdsVisualizerMeshProxyComponentManager* getProxyComponentManager() override { return &proxy_ids_visualizer_mesh_proxy_component_manager_; }
    const ProxyIdsVisualizerMeshProxyComponentManager* getProxyComponentManager() const override { return &proxy_ids_visualizer_mesh_proxy_component_manager_; }

private:
    ProxyIdsVisualizerMeshProxyComponentManager proxy_ids_visualizer_mesh_proxy_component_manager_ = ProxyIdsVisualizerMeshProxyComponentManager(this);
};
