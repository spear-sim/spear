//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpProxyMeshComponentManager.h"

#include <stdint.h> // uint32_t

#include <map>
#include <ranges>  // std::views::filter, std::views::transform
#include <utility> // std::make_pair
#include <vector>

#include <Components/PrimitiveComponent.h>
#include <Containers/Array.h>
#include <Engine/World.h>                // UWorld
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>                // int32, int64
#include <Materials/MaterialInterface.h>
#include <Math/Color.h>                  // FLinearColor
#include <RenderGraphFwd.h>              // FRDGTextureRef
#include <RenderingThread.h>             // ENQUEUE_RENDER_COMMAND, FlushRenderingCommands
#include <RHICommandList.h>              // FRHICommandListImmediate
#include <SceneView.h>                   // FSceneView, FSceneViewFamily
#include <SceneViewExtension.h>          // FAutoRegister, FSceneViewExtensions
#include <ShaderParameterMacros.h>       // FRenderTargetBindingSlots

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/ProxyRenderer.h"
#include "SpCore/SpProxyComponentManager.h"
#include "SpCore/SpProxyIdDesc.h"
#include "SpCore/SpSceneViewExtension.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"

class FRDGBuilder;
class FSceneInterface;
struct FPostProcessingInputs;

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
            UPrimitiveComponent* component = Unreal::toPtr(desc.non_proxy_component_);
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

TArray<UPrimitiveComponent*> ASpProxyMeshComponentManager::GetAllowedComponents() const
{
    SP_ASSERT(IsInitialized());
    return Unreal::toTArray(getProxyComponentManager()->getAllowedComponents());
}

void ASpProxyMeshComponentManager::SetAllowedComponents(const TArray<UPrimitiveComponent*>& AllowedComponents)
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

TArray<UPrimitiveComponent*> ASpProxyMeshComponentManager::GetIgnoredComponents() const
{
    SP_ASSERT(IsInitialized());
    return Unreal::toTArray(getProxyComponentManager()->getIgnoredComponents());
}

void ASpProxyMeshComponentManager::SetIgnoredComponents(const TArray<UPrimitiveComponent*>& IgnoredComponents)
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

TArray<AActor*> ASpProxyMeshComponentManager::getShowOnlyActors()
{
    return {this};
}

std::map<UPrimitiveComponent*, std::vector<uint32_t>> ASpProxyMeshComponentManager::getShowOnlyComponents() const
{
    // In PIE, this manager might not be initialized until its first tick, so we return an empty list instead of asserting.
    if (!IsInitialized()) {
        return {};
    }

    // It is possible for a non-proxy component to be destroyed after this manager has ticked, but before this function is called.
    return Std::toMap<UPrimitiveComponent*, std::vector<uint32_t>>(
        getProxyComponentManager()->getShowOnlyComponents() |
        std::views::filter([](const auto& pair) { const auto& [non_proxy_id, data] = pair; return Unreal::isValid(data.non_proxy_component_); }) |
        std::views::transform([](const auto& pair) { const auto& [non_proxy_id, data] = pair; return std::make_pair(Unreal::toPtr(data.non_proxy_component_), data.hair_group_colors_); }));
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
// FSpProxyIdsVisualizerViewExtension
//

FSpProxyIdsVisualizerViewExtension::FSpProxyIdsVisualizerViewExtension(const FAutoRegister& auto_register) : FSpSceneViewExtension(auto_register)
{
    SP_LOG_CURRENT_FUNCTION();
}

FSpProxyIdsVisualizerViewExtension::~FSpProxyIdsVisualizerViewExtension()
{
    SP_LOG_CURRENT_FUNCTION();
}

void FSpProxyIdsVisualizerViewExtension::initialize(ASpProxyIdsVisualizerComponentManager* manager, FSceneInterface* scene)
{
    SP_ASSERT(manager);
    SP_ASSERT(scene);
    manager_ = manager;
    scene_ = scene;
}

void FSpProxyIdsVisualizerViewExtension::terminate()
{
    manager_ = nullptr;
    scene_ = nullptr;
}

bool FSpProxyIdsVisualizerViewExtension::shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const
{
    SP_ASSERT(view_family);
    SP_ASSERT(view);

    // only handle viewport views of our world's scene, i.e., not scene captures, reflection captures, or planar reflections
    return view_family->Scene == scene_ && !view->bIsSceneCapture && !view->bIsReflectionCapture && !view->bIsPlanarReflection;
}

void FSpProxyIdsVisualizerViewExtension::postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets)
{
    getManager()->postRenderBasePassDeferred_RenderThread(graph_builder, view, render_targets);
}

void FSpProxyIdsVisualizerViewExtension::prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs)
{
    getManager()->prePostProcessPass_RenderThread(graph_builder, view, inputs);
}

void FSpProxyIdsVisualizerViewExtension::postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family)
{
    getManager()->postRenderViewFamily_RenderThread(graph_builder, view_family);
}

//
// ASpProxyIdsVisualizerComponentManager
//

ASpProxyIdsVisualizerComponentManager::ASpProxyIdsVisualizerComponentManager()
{
    // ASpProxyIdsVisualizerComponentManager is intended for debugging in the editor, so keep debug info up to date by default.
    bUpdateDebugInfoEveryTick = true;
}

void ASpProxyIdsVisualizerComponentManager::BeginDestroy()
{
    // In the editor, actors that haven't begun play don't get EndPlay(...) when they're deleted, so we might still be
    // initialized here. Our scene view extension's render-thread callbacks access this actor, so we must terminate it
    // before this actor is destroyed.
    if (scene_view_extension_) {
        terminateSceneViewExtension();
    }

    ASpProxyMeshComponentManager::BeginDestroy();
}

void ASpProxyIdsVisualizerComponentManager::Tick(float delta_time)
{
    ASpProxyMeshComponentManager::Tick(delta_time);

    if (!scene_view_extension_) {
        return;
    }

    // Snapshot our UPROPERTYs every tick, so they can be adjusted interactively in the editor.

    std::map<uint32_t, std::vector<uint32_t>> prim_id_to_hair_group_colors;
    for (auto& [component, hair_group_colors] : getShowOnlyComponents()) {
        if (!hair_group_colors.empty()) {
            Std::insert(prim_id_to_hair_group_colors, component->GetPrimitiveSceneId().PrimIDValue, hair_group_colors);
        }
    }

    float hair_proxy_id_coverage_threshold = HairProxyIdCoverageThreshold;
    float hair_proxy_id_opacity_threshold = HairProxyIdOpacityThreshold;
    float hair_proxy_id_depth_bias = HairProxyIdDepthBias;
    float hair_proxy_id_slope_scaled_depth_bias = HairProxyIdSlopeScaledDepthBias;

    ENQUEUE_RENDER_COMMAND(SpUpdateHairGroupColors)(
        [this, prim_id_to_hair_group_colors = std::move(prim_id_to_hair_group_colors), hair_proxy_id_coverage_threshold, hair_proxy_id_opacity_threshold, hair_proxy_id_depth_bias,
         hair_proxy_id_slope_scaled_depth_bias](FRHICommandListImmediate& rhi_command_list_immediate) mutable -> void {
            SP_ASSERT(dynamic_render_state_rt_.initialized_);
            dynamic_render_state_rt_.prim_id_to_hair_group_colors_          = std::move(prim_id_to_hair_group_colors);
            dynamic_render_state_rt_.hair_proxy_id_coverage_threshold_      = hair_proxy_id_coverage_threshold;
            dynamic_render_state_rt_.hair_proxy_id_opacity_threshold_       = hair_proxy_id_opacity_threshold;
            dynamic_render_state_rt_.hair_proxy_id_depth_bias_              = hair_proxy_id_depth_bias;
            dynamic_render_state_rt_.hair_proxy_id_slope_scaled_depth_bias_ = hair_proxy_id_slope_scaled_depth_bias;
        });
}

void ASpProxyIdsVisualizerComponentManager::postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets)
{
    SP_ASSERT(dynamic_render_state_rt_.initialized_);

    bool skip_unmapped_hair_groups = true;
    FRDGTextureRef pre_hair_scene_color = ProxyRenderer::renderPreHairSceneColor_RenderThread(
        graph_builder,
        view,
        render_targets,
        dynamic_render_state_rt_.prim_id_to_hair_group_colors_,
        skip_unmapped_hair_groups,
        dynamic_render_state_rt_.hair_proxy_id_coverage_threshold_,
        dynamic_render_state_rt_.hair_proxy_id_opacity_threshold_,
        dynamic_render_state_rt_.hair_proxy_id_depth_bias_,
        dynamic_render_state_rt_.hair_proxy_id_slope_scaled_depth_bias_);

    if (pre_hair_scene_color) {
        Std::insert(dynamic_render_state_rt_.pre_hair_scene_colors_, &view, pre_hair_scene_color);
    }
}

void ASpProxyIdsVisualizerComponentManager::prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs)
{
    SP_ASSERT(dynamic_render_state_rt_.initialized_);

    FRDGTextureRef pre_hair_scene_color = nullptr;
    if (Std::containsKey(dynamic_render_state_rt_.pre_hair_scene_colors_, &view)) {
        pre_hair_scene_color = dynamic_render_state_rt_.pre_hair_scene_colors_.at(&view);
    }

    bool skip_unmapped_hair_groups = true;
    ProxyRenderer::renderHairAsSpProxyIds_RenderThread(
        graph_builder,
        view,
        inputs,
        dynamic_render_state_rt_.prim_id_to_hair_group_colors_,
        skip_unmapped_hair_groups,
        dynamic_render_state_rt_.hair_proxy_id_coverage_threshold_,
        dynamic_render_state_rt_.hair_proxy_id_opacity_threshold_,
        dynamic_render_state_rt_.hair_proxy_id_depth_bias_,
        dynamic_render_state_rt_.hair_proxy_id_slope_scaled_depth_bias_,
        pre_hair_scene_color);
}

void ASpProxyIdsVisualizerComponentManager::postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family)
{
    SP_ASSERT(dynamic_render_state_rt_.initialized_);

    // pre_hair_scene_colors_ belongs to this view family's FRDGBuilder, so it must not be used after this point.
    dynamic_render_state_rt_.pre_hair_scene_colors_.clear();
}

void ASpProxyIdsVisualizerComponentManager::initializeImpl()
{
    ASpProxyMeshComponentManager::initializeImpl();

    UWorld* world = GetWorld();
    SP_ASSERT(world);
    SP_ASSERT(world->Scene);

    // Our render command executes before any of our scene view extension's render-thread callbacks.
    ENQUEUE_RENDER_COMMAND(SpInitializeDynamicRenderState)(
        [this](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            SP_ASSERT(!dynamic_render_state_rt_.initialized_);
            dynamic_render_state_rt_ = DynamicRenderState_RenderThread();
            dynamic_render_state_rt_.initialized_ = true;
        });

    scene_view_extension_ = FSceneViewExtensions::NewExtension<FSpProxyIdsVisualizerViewExtension>();
    scene_view_extension_->initialize(this, world->Scene);
}

void ASpProxyIdsVisualizerComponentManager::terminateImpl()
{
    terminateSceneViewExtension();
    ASpProxyMeshComponentManager::terminateImpl();
}

void ASpProxyIdsVisualizerComponentManager::terminateSceneViewExtension()
{
    SP_ASSERT(scene_view_extension_);

    // Our scene view extension's render-thread callbacks access our render-thread state, so we need to flush before we
    // terminate it. We also reset our render-thread state before we flush, so it is guaranteed to be reset before we
    // return.

    ENQUEUE_RENDER_COMMAND(SpTerminateDynamicRenderState)(
        [this](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            SP_ASSERT(dynamic_render_state_rt_.initialized_);
            dynamic_render_state_rt_ = DynamicRenderState_RenderThread(); // also sets initialized_ to false
        });

    FlushRenderingCommands();

    scene_view_extension_->terminate();
    scene_view_extension_ = nullptr;
}
