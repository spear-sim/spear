//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpProxyMeshComponentManager.h"

#include <stdint.h> // uint32_t

#include <map>
#include <utility> // std::move

#include <Components/PrimitiveComponent.h>
#include <Containers/Array.h>
#include <Engine/World.h>                // UWorld
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>                // int32, int64
#include <Materials/MaterialInterface.h>
#include <Math/Color.h>                  // FLinearColor
#include <RenderingThread.h>             // ENQUEUE_RENDER_COMMAND, FlushRenderingCommands
#include <RHICommandList.h>              // FRHICommandListImmediate
#include <SceneView.h>                   // FSceneView, FSceneViewFamily
#include <SceneViewExtension.h>          // FSceneViewExtensions
#include <ShaderParameterMacros.h>       // FRenderTargetBindingSlots

#include "SpCore/Assert.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/SpProxyComponentManager.h"
#include "SpCore/SpProxyIdDesc.h"
#include "SpCore/SpProxyIdRenderer.h"
#include "SpCore/SpSceneViewExtension.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"

class FRDGBuilder;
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

        // It is possible for desc.is_valid_ to be true, but for Unreal::toPtr(desc.non_proxy_component_) or Unreal::toPtr(desc.non_proxy_material_)
        // to return nullptr, e.g., if an actor gets destroyed after SpProxyComponentManager has ticked, but before this
        // function is called.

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

            if (bIncludeDebugInfo) {
                proxy_id_desc.bHasProxyGeometry = desc.has_proxy_geometry_;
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

const std::map<uint32_t, ProxyMeshComponentData>& ASpProxyMeshComponentManager::getShowOnlyComponents() const
{
    SP_ASSERT(IsInitialized());
    return getProxyComponentManager()->getShowOnlyComponents();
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
// ASpProxyIdsComponentManagerVisualizer
//

ASpProxyIdsComponentManagerVisualizer::ASpProxyIdsComponentManagerVisualizer()
{
    // ASpProxyIdsComponentManagerVisualizer is intended for debugging in the editor, so keep debug info up to date by
    // default.
    bUpdateDebugInfoEveryTick = true;
}

void ASpProxyIdsComponentManagerVisualizer::BeginDestroy()
{
    // In the editor, actors that haven't begun play don't get EndPlay(...) when they're deleted, so we might still be
    // initialized here. Our scene view extension's render-thread callbacks access this actor, so we must terminate it
    // before this actor is destroyed.
    if (scene_view_extension_) {
        terminateSceneViewExtension();
    }

    ASpProxyMeshComponentManager::BeginDestroy();
}

void ASpProxyIdsComponentManagerVisualizer::Tick(float delta_time)
{
    // ASpProxyMeshComponentManager::Tick(...) might create proxy components, so we set the color scale first.
    proxy_ids_component_manager_visualizer_.setDiffuseColorScale(ProxyComponentColorScale);

    ASpProxyMeshComponentManager::Tick(delta_time);

    if (!scene_view_extension_) {
        return;
    }

    // Snapshot our UPROPERTYs every tick, so they can be adjusted interactively in the editor.

    ShowOnlyComponentsDesc show_only_components_desc = SpProxyIdRenderer::getShowOnlyComponentsDesc(getShowOnlyComponents());

    FSpProxyIdRenderSettings sp_proxy_id_render_settings = ProxyIdRenderSettings;
    sp_proxy_id_render_settings.skip_unmapped_hair_groups_ = true;

    ENQUEUE_RENDER_COMMAND(SpUpdateProxyIdRenderState)(
        [this, show_only_components_desc = std::move(show_only_components_desc),
         sp_proxy_id_render_settings](FRHICommandListImmediate& rhi_command_list_immediate) mutable -> void {
            SP_ASSERT(dynamic_render_state_rt_.initialized_);
            SpProxyIdRenderer::updateSpProxyIdRenderState_RenderThread(rhi_command_list_immediate, dynamic_render_state_rt_.sp_proxy_id_render_state_, std::move(show_only_components_desc), sp_proxy_id_render_settings);
        });
}

// TSpSceneViewExtension handler interface

void ASpProxyIdsComponentManagerVisualizer::postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets)
{
    SP_ASSERT(dynamic_render_state_rt_.initialized_);
    SpProxyIdRenderer::postRenderBasePassDeferred_RenderThread(graph_builder, view, render_targets, dynamic_render_state_rt_.sp_proxy_id_render_state_);
}

void ASpProxyIdsComponentManagerVisualizer::prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs)
{
    SP_ASSERT(dynamic_render_state_rt_.initialized_);
    SpProxyIdRenderer::prePostProcessPass_RenderThread(graph_builder, view, inputs, dynamic_render_state_rt_.sp_proxy_id_render_state_);
}

void ASpProxyIdsComponentManagerVisualizer::initializeImpl()
{
    proxy_ids_component_manager_visualizer_.setDiffuseColorScale(ProxyComponentColorScale);
    ASpProxyMeshComponentManager::initializeImpl();
    initializeSceneViewExtension();
}

void ASpProxyIdsComponentManagerVisualizer::terminateImpl()
{
    terminateSceneViewExtension();
    ASpProxyMeshComponentManager::terminateImpl();
}

void ASpProxyIdsComponentManagerVisualizer::initializeSceneViewExtension()
{
    SP_ASSERT(!scene_view_extension_);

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

    scene_view_extension_ = FSceneViewExtensions::NewExtension<TSpSceneViewExtension<ViewportViewFilter, ASpProxyIdsComponentManagerVisualizer>>();
    scene_view_extension_->initialize(this, world->Scene); // handler, scene
}

void ASpProxyIdsComponentManagerVisualizer::terminateSceneViewExtension()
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
