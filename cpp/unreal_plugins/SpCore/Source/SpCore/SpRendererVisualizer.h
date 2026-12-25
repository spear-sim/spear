//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Engine/EngineTypes.h>         // EEndPlayReason
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>               // SPCORE_API
#include <SceneView.h>                  // FSceneView, FSceneViewFamily
#include <ShaderParameterMacros.h>      // FRenderTargetBindingSlots
#include <Templates/SharedPointer.h>    // TSharedPtr
#include <Templates/SharedPointerFwd.h> // ESPMode
#include <UObject/ObjectMacros.h>       // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY

#include "SpCore/SpSceneViewExtension.h"

#include "SpRendererVisualizer.generated.h"

class FRDGBuilder;
struct FPostProcessingInputs;

//
// ASpRendererVisualizer renders the viewport with a SPEAR renderer, like USpSceneCaptureComponent2D does when it is
// configured to use that renderer, so users can inspect the renderer in the editor. While the visualizer is initialized,
// it handles the viewport views of its world, see ViewportViewFilter. ASpRendererVisualizer handles initialization,
// ticking, termination, and re-initialization across PIE transitions, and derived classes (e.g., ASpLightingOnlyRendererVisualizer
// and ASpResolveToOpaqueRendererVisualizer) own the render state of their renderer and call into their renderer to do
// the actual work. bEnableSpRendering can be set to false to render the viewport with Unreal's unmodified renderer, for
// comparison.
//
// Only one visualizer can be initialized in each world at a time, so initializing a visualizer terminates every other
// visualizer in its world, see SpRendererUtils::terminateVisualizers(...).
//

UCLASS(Abstract, ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpRendererVisualizer : public AActor
{
    GENERATED_BODY()

public:
    ASpRendererVisualizer();
    ~ASpRendererVisualizer() override;

    // UObject interface
    void BeginDestroy() override;

    // AActor interface
    void BeginPlay() override;
    void EndPlay(const EEndPlayReason::Type end_play_reason) override;
    void Destroyed() override;
    void Tick(float delta_time) override;
    bool ShouldTickIfViewportsOnly() const override { return true; }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void Initialize();

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void Terminate();

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    bool IsInitialized() const { return initialized_; }

    // A debug option. If this is set to false, we don't call postRenderBasePassDeferredImpl_RenderThread(...) or
    // prePostProcessPassImpl_RenderThread(...), so the renderer doesn't modify any buffers. Derived classes can also
    // read this flag to decide how to set up the view, see setupViewImpl(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool bEnableSpRendering = true;

    // TSpSceneViewExtension handler interface
    void setupView(FSceneViewFamily& view_family, FSceneView& view);
    void postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets);
    void prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs);

protected:

    // Called from Initialize(), after our scene view extension is initialized.
    virtual void initializeImpl() {}

    // Called from Terminate(), after our scene view extension is terminated.
    virtual void terminateImpl() {}

    // Called from Tick(...) while we're initialized, so derived classes can snapshot their UPROPERTYs and update their
    // render state, e.g., by enqueuing a render command that calls their renderer's update function.
    virtual void updateRenderState() {}

    // Called on the render thread from Initialize() and Terminate(), so derived classes can reset their render state.
    virtual void resetRenderState_RenderThread() {}

    // Called from the TSpSceneViewExtension handler interface functions above, after asserting that we're initialized.
    virtual void setupViewImpl(FSceneViewFamily& view_family, FSceneView& view) {}
    virtual void postRenderBasePassDeferredImpl_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets) {}
    virtual void prePostProcessPassImpl_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs) {}

private:

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    bool bIsInitialized = false;

    bool request_reinitialize_ = false;
    bool initialized_ = false;

    TSharedPtr<TSpSceneViewExtension<ViewportViewFilter, ASpRendererVisualizer>, ESPMode::ThreadSafe> scene_view_extension_ = nullptr;

    // Only accessed on the render thread.
    bool initialized_rt_ = false;
    bool enable_sp_rendering_rt_ = false;
};
