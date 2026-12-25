//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpRendererVisualizer.h"

#include <Engine/EngineBaseTypes.h> // ETickingGroup
#include <Engine/EngineTypes.h>     // EEndPlayReason
#include <Engine/World.h>           // UWorld
#include <GameFramework/Actor.h>
#include <RenderingThread.h>        // ENQUEUE_RENDER_COMMAND, FlushRenderingCommands
#include <RHICommandList.h>         // FRHICommandListImmediate
#include <SceneView.h>              // FSceneView, FSceneViewFamily
#include <SceneViewExtension.h>     // FSceneViewExtensions
#include <ShaderParameterMacros.h>  // FRenderTargetBindingSlots

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/SpRendererUtils.h"
#include "SpCore/SpSceneViewExtension.h"
#include "SpCore/Unreal.h"

ASpRendererVisualizer::ASpRendererVisualizer()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.bTickEvenWhenPaused = true;
    PrimaryActorTick.TickGroup = ETickingGroup::TG_PrePhysics;
}

ASpRendererVisualizer::~ASpRendererVisualizer()
{
    SP_LOG_CURRENT_FUNCTION();
}

void ASpRendererVisualizer::BeginDestroy()
{
    // In the editor, actors that haven't begun play don't get EndPlay(...) when they're deleted, so we might still be
    // initialized here. Our scene view extension's render-thread callbacks access this actor, so we must terminate it
    // before this actor is destroyed.
    Terminate();

    AActor::BeginDestroy();
}

void ASpRendererVisualizer::BeginPlay()
{
    SP_LOG_CURRENT_FUNCTION();

    AActor::BeginPlay();

    // If we're in a PIE world and our editor world counterpart is initialized, it means the user called Initialize() in
    // the editor, then pressed play to initiate a PIE session. Our scene view extension isn't duplicated into the PIE
    // world, so we initialize in Tick(...), like ASpProxyComponentManager::BeginPlay() does. bIsInitialized is
    // transient, so it isn't saved with the level, but this means it isn't duplicated into the PIE world either, so we
    // check our counterpart instead.
    ASpRendererVisualizer* editor_world_counterpart = Unreal::getEditorWorldCounterpartActor(this);
    if (editor_world_counterpart && editor_world_counterpart->IsInitialized()) {
        request_reinitialize_ = true;
    }
}

void ASpRendererVisualizer::EndPlay(const EEndPlayReason::Type end_play_reason)
{
    SP_LOG_CURRENT_FUNCTION();

    Terminate();
    AActor::EndPlay(end_play_reason);
}

void ASpRendererVisualizer::Destroyed()
{
    SP_LOG_CURRENT_FUNCTION();

    // In the editor, deleting an actor that hasn't begun play calls Destroyed(), but not EndPlay(...), and BeginDestroy()
    // isn't called until the next garbage collection, so we would keep rendering the viewport until then. So we
    // terminate here, while our components are still registered.
    Terminate();
    AActor::Destroyed();
}

void ASpRendererVisualizer::Tick(float delta_time)
{
    AActor::Tick(delta_time);

    if (request_reinitialize_) {
        request_reinitialize_ = false;
        Terminate(); // no-op unless Initialize() has already been called in the PIE world
        Initialize();
    }

    if (!IsInitialized()) {
        return;
    }

    // Snapshot bEnableSpRendering every tick, so it can be adjusted interactively in the editor.
    bool enable_sp_rendering = bEnableSpRendering;
    ENQUEUE_RENDER_COMMAND(SpUpdateEnableSpRendering)(
        [this, enable_sp_rendering](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            enable_sp_rendering_rt_ = enable_sp_rendering;
        });

    updateRenderState();
}

void ASpRendererVisualizer::Initialize()
{
    if (IsInitialized()) {
        return;
    }

    UWorld* world = GetWorld();
    SP_ASSERT(world);
    SP_ASSERT(world->Scene);

    // Only one visualizer can be initialized in each world at a time. Visualizers in other worlds (e.g., the editor
    // world during a PIE session) are unaffected.
    SpRendererUtils::terminateVisualizers(world);

    // Our render command executes before any of our scene view extension's render-thread callbacks.
    bool enable_sp_rendering = bEnableSpRendering;
    ENQUEUE_RENDER_COMMAND(SpInitializeRenderState)(
        [this, enable_sp_rendering](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            SP_ASSERT(!initialized_rt_);
            resetRenderState_RenderThread();
            initialized_rt_ = true;
            enable_sp_rendering_rt_ = enable_sp_rendering;
        });

    scene_view_extension_ = FSceneViewExtensions::NewExtension<TSpSceneViewExtension<ViewportViewFilter, ASpRendererVisualizer>>();
    scene_view_extension_->initialize(this, world->Scene); // handler, scene

    initializeImpl();
    SpRendererUtils::registerVisualizer(this, [this]() -> void { Terminate(); });

    initialized_ = true;
    bIsInitialized = true;
}

void ASpRendererVisualizer::Terminate()
{
    if (!IsInitialized()) {
        return;
    }

    SP_ASSERT(scene_view_extension_);

    SpRendererUtils::unregisterVisualizer(this);
    terminateImpl();

    // Our scene view extension's render-thread callbacks access our render-thread state, so we need to flush before we
    // terminate it. We also reset our render-thread state before we flush, so it is guaranteed to be reset before we
    // return.

    ENQUEUE_RENDER_COMMAND(SpTerminateRenderState)(
        [this](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            SP_ASSERT(initialized_rt_);
            resetRenderState_RenderThread();
            initialized_rt_ = false;
            enable_sp_rendering_rt_ = false;
        });

    FlushRenderingCommands(); // not needed in Initialize(), but needed here because we might be destroyed after returning

    scene_view_extension_->terminate();
    scene_view_extension_ = nullptr;

    initialized_ = false;
    bIsInitialized = false;
}

// TSpSceneViewExtension handler interface

void ASpRendererVisualizer::setupView(FSceneViewFamily& view_family, FSceneView& view)
{
    SP_ASSERT(initialized_);
    setupViewImpl(view_family, view);
}

void ASpRendererVisualizer::postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets)
{
    SP_ASSERT(initialized_rt_);
    if (enable_sp_rendering_rt_) {
        postRenderBasePassDeferredImpl_RenderThread(graph_builder, view, render_targets);
    }
}

void ASpRendererVisualizer::prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs)
{
    SP_ASSERT(initialized_rt_);
    if (enable_sp_rendering_rt_) {
        prePostProcessPassImpl_RenderThread(graph_builder, view, inputs);
    }
}
