//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // uint32_t

#include <map>
#include <vector>

#include <Containers/Array.h>
#include <HAL/Platform.h>               // int32, int64, SPCORE_API
#include <Math/Color.h>                 // FLinearColor
#include <RenderGraphFwd.h>             // FRDGTextureRef
#include <SceneView.h>                  // FSceneView, FSceneViewFamily
#include <SceneViewExtension.h>         // FAutoRegister
#include <ShaderParameterMacros.h>      // FRenderTargetBindingSlots
#include <Templates/SharedPointer.h>    // TSharedPtr
#include <Templates/SharedPointerFwd.h> // ESPMode
#include <UObject/ObjectMacros.h>       // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY

#include "SpCore/Assert.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/SpProxyComponentManager.h"
#include "SpCore/SpProxyIdDesc.h"
#include "SpCore/SpSceneViewExtension.h"

#include "SpProxyMeshComponentManager.generated.h"

class AActor;
class ASpProxyIdsVisualizerComponentManager;
class FRDGBuilder;
class FSceneInterface;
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
    // Public interface for USpSceneCaptureComponent2D. A scene capture that renders with this manager adds these actors
    // and components to its show-only lists before every capture, see USpSceneCaptureComponent2D::UpdateSceneCaptureContents(...).
    // These lists include this manager, which owns all proxy components, and every non-proxy component that needs to be
    // rendered directly (e.g., grooms), see ProxyMeshComponentManager::getShowOnlyComponents().
    //

    // getShowOnlyComponents() also returns the color that each hair group of each groom is drawn with, where the color
    // for hair group i is at index i, i.e., its proxy ID for ASpProxyIdsComponentManager, or a random color for
    // ASpProxyIdsVisualizerComponentManager, see ProxyMeshComponentManager::createProxyComponents(...) for
    // UGroomComponent.

    TArray<AActor*> getShowOnlyActors();
    std::map<UPrimitiveComponent*, std::vector<uint32_t>> getShowOnlyComponents() const;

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

//
// Grooms don't get proxy components, so ASpProxyIdsVisualizerComponentManager draws each hair group with a random color
// in the viewport, using the same render passes that USpSceneCaptureComponent2D uses to draw proxy IDs, see
// ProxyRenderer::renderHairAsSpProxyIds_RenderThread(...). FSpProxyIdsVisualizerViewExtension handles the viewport
// views of the manager's world, i.e., views of the world's scene that aren't scene captures, and forwards its callbacks
// to the manager. The renderer applies exposure and tonemapping after our passes, so the colors in the viewport are
// approximate.
//

class FSpProxyIdsVisualizerViewExtension : public FSpSceneViewExtension
{
public:
    FSpProxyIdsVisualizerViewExtension(const FAutoRegister& auto_register);
    ~FSpProxyIdsVisualizerViewExtension() override;

    void initialize(ASpProxyIdsVisualizerComponentManager* manager, FSceneInterface* scene);
    void terminate();

protected:
    bool isInitialized() const override { return manager_ != nullptr; }
    bool shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const override;

    void postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets) override;
    void prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs) override;
    void postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family) override;

private:
    ASpProxyIdsVisualizerComponentManager* getManager() const { SP_ASSERT(manager_); return manager_; };

    ASpProxyIdsVisualizerComponentManager* manager_ = nullptr;
    FSceneInterface* scene_ = nullptr;
};

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpProxyIdsVisualizerComponentManager : public ASpProxyMeshComponentManager
{
    GENERATED_BODY()

public:
    ASpProxyIdsVisualizerComponentManager();

    // UObject interface
    void BeginDestroy() override;

    // AActor interface
    void Tick(float delta_time) override;

    // These properties have the same meaning as the corresponding properties of USpSceneCaptureComponent2D, except that
    // they apply to the random colors that we draw in the viewport instead of proxy IDs. Changes take effect on the next
    // tick, so they can be adjusted interactively in the editor.

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float HairProxyIdCoverageThreshold = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float HairProxyIdOpacityThreshold = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0))
    float HairProxyIdDepthBias = 1e-6f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0))
    float HairProxyIdSlopeScaledDepthBias = 1.0f;

    //
    // Called from FSpProxyIdsVisualizerViewExtension
    //

    void postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets);
    void prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs);
    void postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family);

protected:

    //
    // ASpProxyComponentManager interface
    //

    void initializeImpl() override;
    void terminateImpl() override;

    ProxyIdsVisualizerProxyMeshComponentManager* getProxyComponentManager() override { return &proxy_ids_visualizer_proxy_mesh_component_manager_; }
    const ProxyIdsVisualizerProxyMeshComponentManager* getProxyComponentManager() const override { return &proxy_ids_visualizer_proxy_mesh_component_manager_; }

private:

    // Render-thread state that can change every tick, see Tick(...).
    struct DynamicRenderState_RenderThread
    {
        bool initialized_ = false;

        // The color for each hair group of each groom, keyed by FPrimitiveComponentId, see getShowOnlyComponents().
        std::map<uint32_t, std::vector<uint32_t>> prim_id_to_hair_group_colors_;

        // Snapshots of the corresponding UPROPERTYs.
        float hair_proxy_id_coverage_threshold_      = 0.0f;
        float hair_proxy_id_opacity_threshold_       = 0.0f;
        float hair_proxy_id_depth_bias_              = 0.0f;
        float hair_proxy_id_slope_scaled_depth_bias_ = 0.0f;

        // A copy of scene color from before hair strands are composited into it for each view, see
        // ProxyRenderer::renderPreHairSceneColor_RenderThread(...). Only valid between postRenderBasePassDeferred_RenderThread(...)
        // and postRenderViewFamily_RenderThread(...) in the same FRDGBuilder.
        std::map<const FSceneView*, FRDGTextureRef> pre_hair_scene_colors_;
    };

    void terminateSceneViewExtension();

    ProxyIdsVisualizerProxyMeshComponentManager proxy_ids_visualizer_proxy_mesh_component_manager_ = ProxyIdsVisualizerProxyMeshComponentManager(this);

    TSharedPtr<FSpProxyIdsVisualizerViewExtension, ESPMode::ThreadSafe> scene_view_extension_ = nullptr;
    DynamicRenderState_RenderThread dynamic_render_state_rt_;
};
