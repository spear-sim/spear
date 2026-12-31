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
#include <Templates/Casts.h>

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/SpProxyComponentManager.h"
#include "SpCore/SpProxyIdDesc.h"
#include "SpCore/SpProxyIdRenderer.h"
#include "SpCore/SpRendererUtils.h"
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
// ASpProxyIdsComponentManager
//

ASpProxyIdsComponentManager::ASpProxyIdsComponentManager()
{
    SP_LOG_CURRENT_FUNCTION();
}

ASpProxyIdsComponentManager::~ASpProxyIdsComponentManager()
{
    SP_LOG_CURRENT_FUNCTION();
}

void ASpProxyIdsComponentManager::BeginPlay()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpProxyMeshComponentManager::BeginPlay();
}

void ASpProxyIdsComponentManager::EndPlay(const EEndPlayReason::Type end_play_reason)
{
    SP_LOG_CURRENT_FUNCTION();
    ASpProxyMeshComponentManager::EndPlay(end_play_reason);
}

void ASpProxyIdsComponentManager::Destroyed()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpProxyMeshComponentManager::Destroyed();
}

//
// ASpProxyIdsComponentManagerVisualizer
//

ASpProxyIdsComponentManagerVisualizer::ASpProxyIdsComponentManagerVisualizer()
{
    SP_LOG_CURRENT_FUNCTION();

    // ASpProxyIdsComponentManagerVisualizer is intended for debugging in the editor, so keep debug info up to date by
    // default.
    bUpdateDebugInfoEveryTick = true;
}

ASpProxyIdsComponentManagerVisualizer::~ASpProxyIdsComponentManagerVisualizer()
{
    SP_LOG_CURRENT_FUNCTION();
}

void ASpProxyIdsComponentManagerVisualizer::BeginPlay()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpProxyMeshComponentManager::BeginPlay();
}

void ASpProxyIdsComponentManagerVisualizer::EndPlay(const EEndPlayReason::Type end_play_reason)
{
    SP_LOG_CURRENT_FUNCTION();
    ASpProxyMeshComponentManager::EndPlay(end_play_reason);
}

void ASpProxyIdsComponentManagerVisualizer::Destroyed()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpProxyMeshComponentManager::Destroyed();
}

void ASpProxyIdsComponentManagerVisualizer::BeginDestroy()
{
    SP_LOG_CURRENT_FUNCTION();

    // Deleting this actor terminates it in Destroyed(), and ending play terminates it in EndPlay(...), but neither is
    // called when an editor world is torn down, so we might still be initialized here. Our scene view extension's
    // render-thread callbacks access this actor, and ASpRendererVisualizer stores a pointer to this actor, so we must
    // terminate them before this actor is destroyed. We don't call Terminate(), because it unregisters and destroys
    // components, which might already be partially destroyed by the garbage collector.
    if (scene_view_extension_) {
        terminateVisualizer();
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

    ENQUEUE_RENDER_COMMAND(SpUpdateProxyIdRenderState)(
        [this, show_only_components_desc = std::move(show_only_components_desc),
         sp_proxy_id_render_settings](FRHICommandListImmediate& rhi_command_list_immediate) mutable -> void {
            SP_ASSERT(dynamic_render_state_rt_.initialized_);
            SpProxyIdRenderer::updateSpProxyIdRenderState_RenderThread(rhi_command_list_immediate, dynamic_render_state_rt_.sp_proxy_id_render_state_, std::move(show_only_components_desc), sp_proxy_id_render_settings);
        });
}

// TSpSceneViewExtension handler interface

void ASpProxyIdsComponentManagerVisualizer::setupView(FSceneViewFamily& view_family, FSceneView& view)
{
    // We render the same primitives that USpSceneCaptureComponent2D::UpdateSceneCaptureContents(...) adds to its
    // show-only lists, i.e., the proxy components that we own and our show-only components, and we set them the same
    // way that GetShowOnlyAndHiddenComponents(...) in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp
    // does for scene captures. Therefore, the viewport doesn't contain any geometry that doesn't have a proxy ID.

    view.ShowOnlyPrimitives.Emplace();

    for (auto component : GetComponents()) {
        UPrimitiveComponent* primitive_component = Cast<UPrimitiveComponent>(component);
        if (primitive_component) {
            view.ShowOnlyPrimitives->Add(primitive_component->GetPrimitiveSceneId());
        }
    }

    // It is possible for a non-proxy component to be destroyed after we have ticked, but before this function is
    // called.
    for (auto& [non_proxy_component_id, proxy_mesh_component_data] : getShowOnlyComponents()) {
        if (Unreal::isValid(proxy_mesh_component_data.non_proxy_component_)) {
            view.ShowOnlyPrimitives->Add(Unreal::toPtr(proxy_mesh_component_data.non_proxy_component_)->GetPrimitiveSceneId());
        }
    }
}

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
    // Only one visualizer can be initialized in each world at a time, see ASpRendererVisualizer.
    UWorld* world = GetWorld();
    SP_ASSERT(world);
    SpRendererUtils::terminateVisualizers(world);

    proxy_ids_component_manager_visualizer_.setDiffuseColorScale(ProxyComponentColorScale);
    ASpProxyMeshComponentManager::initializeImpl();
    initializeVisualizer();
}

void ASpProxyIdsComponentManagerVisualizer::terminateImpl()
{
    terminateVisualizer();
    ASpProxyMeshComponentManager::terminateImpl();
}

void ASpProxyIdsComponentManagerVisualizer::initializeVisualizer()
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

    SpRendererUtils::registerVisualizer(this, [this]() -> void { Terminate(); });
}

void ASpProxyIdsComponentManagerVisualizer::terminateVisualizer()
{
    SP_ASSERT(scene_view_extension_);

    SpRendererUtils::unregisterVisualizer(this);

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
