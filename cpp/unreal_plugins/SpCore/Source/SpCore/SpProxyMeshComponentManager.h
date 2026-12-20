//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Containers/Array.h>
#include <HAL/Platform.h>         // int32, int64, SPCORE_API
#include <Math/Color.h>           // FLinearColor
#include <UObject/ObjectMacros.h> // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY

#include "SpCore/Assert.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/SpProxyComponentManager.h"
#include "SpCore/SpProxyIdDesc.h"

#include "SpProxyMeshComponentManager.generated.h"

class AActor;
class USceneComponent;

//
// ASpProxyMeshComponentManager is an abstract ASpProxyComponentManager that exposes a ProxyMeshComponentManager's state
// (proxy ID descs, allow and ignore lists, unregister delay, per-instance IDs) to Python. Derived classes own a
// concrete ProxyMeshComponentManager subclass and return it from getProxyComponentManager().
//

UCLASS(Abstract, ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpProxyMeshComponentManager : public ASpProxyComponentManager
{
    GENERATED_BODY()

public:

    // AActor interface
    void Tick(float delta_time) override;

    //
    // Public interface for Python users
    //

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<FSpProxyIdDesc> GetSpProxyIdDescs(bool bIncludeDebugInfo = false) const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<AActor*> GetAllowedActors() const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetAllowedActors(const TArray<AActor*>& AllowedActors);

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<USceneComponent*> GetAllowedComponents() const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetAllowedComponents(const TArray<USceneComponent*>& AllowedComponents);

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<AActor*> GetIgnoredActors() const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetIgnoredActors(const TArray<AActor*>& IgnoredActors);

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<USceneComponent*> GetIgnoredComponents() const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetIgnoredComponents(const TArray<USceneComponent*>& IgnoredComponents);

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    int32 GetUnregisterDelayFrames() const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetUnregisterDelayFrames(int32 InUnregisterDelayFrames);

    // Changes only affect proxy components that are created after the change, so call Rebuild() after calling SetUsePerInstanceIds(...).
    UFUNCTION(BlueprintCallable, Category="SPEAR")
    bool GetUsePerInstanceIds() const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetUsePerInstanceIds(bool bInUsePerInstanceIds);

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static FLinearColor GetReservedIdAsLinearColor();

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static int64 GetReservedId();

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool bUpdateDebugInfoEveryTick = false;

protected:

    //
    // ASpProxyComponentManager interface
    //

    void initializeImpl() override;
    void terminateImpl() override;

    ProxyMeshComponentManager* getProxyComponentManager() override { SP_ASSERT(false); return nullptr; }
    const ProxyMeshComponentManager* getProxyComponentManager() const override { SP_ASSERT(false); return nullptr; }

private:

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    int32 UnregisterDelayFrames = -1;

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    bool bUsePerInstanceIds = false;

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    TArray<FSpProxyIdDesc> ProxyIdDescs;
};

//
// ASpProxyIdsComponentManager and ASpProxyIdsVisualizerComponentManager choose a proxy strategy by owning a
// ProxyIdsProxyMeshComponentManager or a ProxyIdsVisualizerProxyMeshComponentManager, see ProxyMeshComponentManager.h.
// ASpProxyIdsComponentManager renders proxy components only in scene captures, and is used by SegmentationService
// (python/spear/services/segmentation_service.py). ASpProxyIdsVisualizerComponentManager renders proxy components
// with random colors in the viewport, so users can inspect the segmentation in the editor.
//

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpProxyIdsComponentManager : public ASpProxyMeshComponentManager
{
    GENERATED_BODY()

protected:
    ProxyIdsProxyMeshComponentManager* getProxyComponentManager() override { return &proxy_ids_proxy_mesh_component_manager_; }
    const ProxyIdsProxyMeshComponentManager* getProxyComponentManager() const override { return &proxy_ids_proxy_mesh_component_manager_; }

private:
    ProxyIdsProxyMeshComponentManager proxy_ids_proxy_mesh_component_manager_ = ProxyIdsProxyMeshComponentManager(this);
};

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpProxyIdsVisualizerComponentManager : public ASpProxyMeshComponentManager
{
    GENERATED_BODY()

public:
    ASpProxyIdsVisualizerComponentManager();

protected:
    ProxyIdsVisualizerProxyMeshComponentManager* getProxyComponentManager() override { return &proxy_ids_visualizer_proxy_mesh_component_manager_; }
    const ProxyIdsVisualizerProxyMeshComponentManager* getProxyComponentManager() const override { return &proxy_ids_visualizer_proxy_mesh_component_manager_; }

private:
    ProxyIdsVisualizerProxyMeshComponentManager proxy_ids_visualizer_proxy_mesh_component_manager_ = ProxyIdsVisualizerProxyMeshComponentManager(this);
};
