//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // uint32_t

#include <map>

#include <Containers/Array.h>
#include <Engine/EngineTypes.h>         // EEndPlayReason
#include <HAL/Platform.h>               // int32, int64, SPCORE_API
#include <Math/Color.h>                 // FLinearColor
#include <SceneView.h>                  // FSceneView, FSceneViewFamily
#include <ShaderParameterMacros.h>      // FRenderTargetBindingSlots
#include <Templates/SharedPointer.h>    // TSharedPtr
#include <Templates/SharedPointerFwd.h> // ESPMode
#include <UObject/ObjectMacros.h>       // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY

#include "SpCore/Assert.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/SpProxyComponentManager.h"
#include "SpCore/SpProxyIdDesc.h"
#include "SpCore/SpProxyIdRenderer.h"
#include "SpCore/SpSceneViewExtension.h"

#include "SpProxyMeshComponentManager.generated.h"

class AActor;
class FRDGBuilder;
class UPrimitiveComponent;
struct FPostProcessingInputs;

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
    TArray<UPrimitiveComponent*> GetAllowedComponents() const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetAllowedComponents(const TArray<UPrimitiveComponent*>& AllowedComponents);

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<AActor*> GetIgnoredActors() const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetIgnoredActors(const TArray<AActor*>& IgnoredActors);

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    TArray<UPrimitiveComponent*> GetIgnoredComponents() const;

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    void SetIgnoredComponents(const TArray<UPrimitiveComponent*>& IgnoredComponents);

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

    //
    // Public interface for USpSceneCaptureComponent2D, which renders every non-proxy component that doesn't have proxy
    // geometry (i.e., grooms and non-Nanite mesh components), see ProxyMeshComponentManager::getShowOnlyComponents()
    // and USpSceneCaptureComponent2D::UpdateSceneCaptureContents(...). Must only be called if this manager is
    // initialized.
    //

    const std::map<uint32_t, ProxyMeshComponentData>& getShowOnlyComponents() const;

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
// ASpProxyIdsComponentManager and ASpProxyIdsComponentManagerVisualizer choose a proxy strategy by owning a ProxyIdsComponentManager
// or a ProxyIdsComponentManagerVisualizer, see ProxyMeshComponentManager.h. ASpProxyIdsComponentManager renders proxy
// components only in scene captures, and is used by SegmentationService (python/spear/services/segmentation_service.py).
// ASpProxyIdsComponentManagerVisualizer renders proxy components with random colors in the viewport, so users can
// inspect the segmentation in the editor.
//

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpProxyIdsComponentManager : public ASpProxyMeshComponentManager
{
    GENERATED_BODY()

public:
    ASpProxyIdsComponentManager();
    ~ASpProxyIdsComponentManager() override;

    // AActor interface
    void BeginPlay() override;
    void EndPlay(const EEndPlayReason::Type end_play_reason) override;
    void Destroyed() override;

protected:
    ProxyIdsComponentManager* getProxyComponentManager() override { return &proxy_ids_component_manager_; }
    const ProxyIdsComponentManager* getProxyComponentManager() const override { return &proxy_ids_component_manager_; }

private:
    ProxyIdsComponentManager proxy_ids_component_manager_ = ProxyIdsComponentManager(this);
};

//
// Grooms and non-Nanite mesh components don't get proxy components, so ASpProxyIdsComponentManagerVisualizer draws each
// hair group, material slot, and instance with a random color in the viewport, using the same render passes that USpSceneCaptureComponent2D
// uses to draw proxy IDs, see SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
// While the visualizer is initialized, it handles the viewport views of its world, see ViewportViewFilter. Like USpSceneCaptureComponent2D,
// it only renders its proxy components and show-only components, so the viewport contains exactly what a scene capture
// would contain. The renderer applies exposure and tonemapping after our passes, so the colors in the viewport are
// approximate.
//

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpProxyIdsComponentManagerVisualizer : public ASpProxyMeshComponentManager
{
    GENERATED_BODY()

public:
    ASpProxyIdsComponentManagerVisualizer();
    ~ASpProxyIdsComponentManagerVisualizer() override;

    // UObject interface
    void BeginDestroy() override;

    // AActor interface
    void BeginPlay() override;
    void EndPlay(const EEndPlayReason::Type end_play_reason) override;
    void Destroyed() override;
    void Tick(float delta_time) override;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    FSpProxyIdRenderSettings ProxyIdRenderSettings;

    // Scales the random colors of proxy components (i.e., Nanite mesh components), so they are easy to distinguish from
    // components that don't have proxy geometry. Changes only affect proxy components that are created after the
    // change, so call Rebuild() after changing this value.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    float ProxyComponentColorScale = 0.35f;

    // TSpSceneViewExtension handler interface
    void setupView(FSceneViewFamily& view_family, FSceneView& view);
    void postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets);
    void prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs);

protected:

    //
    // ASpProxyComponentManager interface
    //

    void initializeImpl() override;
    void terminateImpl() override;

    ProxyIdsComponentManagerVisualizer* getProxyComponentManager() override { return &proxy_ids_component_manager_visualizer_; }
    const ProxyIdsComponentManagerVisualizer* getProxyComponentManager() const override { return &proxy_ids_component_manager_visualizer_; }

private:

    // Render-thread state that can change every tick, see Tick(...).
    struct DynamicRenderState_RenderThread
    {
        bool initialized_ = false;
        SpProxyIdRenderState sp_proxy_id_render_state_;
    };

    // Initialize and terminate our render-thread state, our scene view extension, and our registration with SpRendererUtils,
    // but not our proxy components, so BeginDestroy() can call terminateVisualizer() without calling Terminate().
    void initializeVisualizer();
    void terminateVisualizer();

    ProxyIdsComponentManagerVisualizer proxy_ids_component_manager_visualizer_ = ProxyIdsComponentManagerVisualizer(this);

    TSharedPtr<TSpSceneViewExtension<ViewportViewFilter, ASpProxyIdsComponentManagerVisualizer>, ESPMode::ThreadSafe> scene_view_extension_ = nullptr;
    DynamicRenderState_RenderThread dynamic_render_state_rt_;
};
