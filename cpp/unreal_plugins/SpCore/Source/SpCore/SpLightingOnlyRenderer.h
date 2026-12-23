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

#include "SpCore/ScopedConsoleVariable.h"
#include "SpCore/SpSceneViewExtension.h"

#include "SpLightingOnlyRenderer.generated.h"

class FRDGBuilder;
class FRHICommandListBase;

USTRUCT(BlueprintType)
struct SPCORE_API FSpLightingOnlyRenderSettings
{
    GENERATED_BODY()

    // If this is set to true, SpLightingOnlyRenderer keeps material AO, otherwise it removes material AO if it is
    // possible to do so. Material AO can only be removed if the GBuffer stores it separately, e.g., not if static
    // lighting is allowed, in which case it is always kept, see SpCore/Shaders/SpOverwriteGBufferMaterialsWithLightingOnlyMaterial.usf.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool bKeepMaterialAO = false;

    // SpLightingOnlyRenderer draws translucent surfaces into the GBuffer as opaque lit surfaces. Translucent pixels
    // whose opacity is less than or equal to this threshold are discarded, so the surfaces behind them are lit instead.
    // Opacity is in [0, 1], so a threshold of 1 (the default) discards every translucent pixel, and a threshold of 0
    // keeps every translucent pixel with nonzero opacity. The Translucency show flag must be disabled in the view, see
    // SpLightingOnlyRenderer::drawTranslucentSurfacesIntoGBuffer_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float TranslucentOpacityThreshold = 1.0f;
};

struct SpLightingOnlyRenderState
{
    FSpLightingOnlyRenderSettings sp_lighting_only_render_settings_;
};

class SpLightingOnlyRenderer
{
public:
    SpLightingOnlyRenderer() = delete;
    ~SpLightingOnlyRenderer() = delete;

    static void updateSpLightingOnlyRenderState_RenderThread(
        FRHICommandListBase& rhi_command_list,
        SpLightingOnlyRenderState& sp_lighting_only_render_state,
        const FSpLightingOnlyRenderSettings& sp_lighting_only_render_settings);

    static void postRenderBasePassDeferred_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpLightingOnlyRenderState& sp_lighting_only_render_state);

private:

    // Called after the base pass, before drawTranslucentSurfacesIntoGBuffer_RenderThread(...).
    //
    // Goal: light hair cards and hair meshes like any other surface. Pixels that use the hair shading model store the
    // hair tangent instead of the normal, so we replace it with the surface's vertex normal, i.e., the normal of the
    // hair card or hair mesh itself.
    //
    // Preconditions: the GBuffer and scene depth contain the opaque and masked surfaces that Unreal's base pass drew.
    // Substrate is disabled, i.e., the GBuffer uses the legacy layout.
    //
    // Postconditions: wherever an opaque or masked surface that uses the hair shading model is visible in the GBuffer, GBufferA.rgb
    // contains its vertex normal (flipped for back faces of two-sided materials), and GBufferB still contains the hair
    // shading model, which overwriteGBufferMaterialsWithLightingOnlyMaterial_RenderThread(...) converts. Every other
    // pixel is unchanged. Nanite meshes aren't drawn, so their hair pixels keep the hair tangent. See SpCore/Shaders/SpOverwriteGBufferHairNormalsWithVertexNormals.usf.

    static void overwriteGBufferHairNormalsWithVertexNormals_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view);

    // Called after overwriteGBufferHairNormalsWithVertexNormals_RenderThread(...), before overwriteGBufferMaterialsWithLightingOnlyMaterial_RenderThread(...).
    //
    // Goal: draw translucent surfaces into the GBuffer as if they were opaque, so the deferred lighting passes light
    // them like opaque surfaces. Otherwise, Unreal's renderer would light them in a separate forward pass, with
    // different lighting than opaque surfaces, and blend them with the surfaces behind them.
    //
    // Preconditions: the GBuffer, scene color, and scene depth contain the opaque and masked surfaces that Unreal's
    // base pass drew. The Translucency show flag is disabled in the view, so Unreal's renderer won't also draw
    // translucent surfaces in its translucency pass. Substrate is disabled, i.e., the GBuffer uses the legacy layout.
    //
    // Postconditions: wherever a translucent surface passes the depth test and its opacity is greater than sp_lighting_only_render_settings.TranslucentOpacityThreshold,
    // the GBuffer contains that surface (with the default lit shading model, its vertex normal if its material uses the
    // hair shading model, and the LightingOnlyOverride diffuse constant as its base color), scene depth contains its
    // depth, and scene color is 0, so the pixel doesn't keep emissive or precomputed lighting from the surface behind
    // it. Every other pixel is unchanged. See SpCore/Shaders/SpDrawTranslucentSurfacesIntoGBuffer.usf.

    static void drawTranslucentSurfacesIntoGBuffer_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FSpLightingOnlyRenderSettings& sp_lighting_only_render_settings);

    // Called after drawTranslucentSurfacesIntoGBuffer_RenderThread(...).
    //
    // Goal: make the final image show only the diffuse lighting that each surface receives, i.e., as if every surface
    // had the same constant diffuse color and no specular or other view-dependent lighting. The LightingOnlyOverride
    // show flag doesn't achieve this on its own. Unreal's renderer replaces the diffuse color with a constant in its
    // own base pass and lighting passes, but it doesn't replace the base color stored in the GBuffer, so passes that
    // read the stored base color directly (e.g., the subsurface recombine pass) still apply each material's base color.
    // Likewise, Unreal's renderer replaces the specular color with 0, but some shading models (e.g., clear coat, cloth,
    // eye, and hair) have view-dependent terms that don't depend on the specular color. So we overwrite the stored base
    // color with the constant, and we convert these shading models to the default lit shading model, whose only
    // view-dependent term depends on the specular color.
    //
    // Preconditions: the GBuffer contains every surface that will be lit, including the translucent surfaces that drawTranslucentSurfacesIntoGBuffer_RenderThread(...)
    // drew, and hair pixels store vertex normals instead of hair tangents, see overwriteGBufferHairNormalsWithVertexNormals_RenderThread(...).
    // Substrate is disabled, i.e., the GBuffer uses the legacy layout.
    //
    // Postconditions: every pixel that isn't unlit stores the LightingOnlyOverride diffuse constant as its base color
    // (or white for subsurface profile pixels, because the subsurface recombine pass applies the stored base color
    // again), a specular value of 0, and a shading model without view-dependent terms that don't depend on the specular
    // color. Hair pixels, which store vertex normals (see overwriteGBufferHairNormalsWithVertexNormals_RenderThread(...)),
    // are converted to the default lit shading model. If sp_lighting_only_render_settings.bKeepMaterialAO is false and
    // the GBuffer stores material AO separately, material AO is 1. See SpCore/Shaders/SpOverwriteGBufferMaterialsWithLightingOnlyMaterial.usf.

    static void overwriteGBufferMaterialsWithLightingOnlyMaterial_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FSpLightingOnlyRenderSettings& sp_lighting_only_render_settings);
};

//
// ASpLightingOnlyRendererVisualizer renders the viewport with SpLightingOnlyRenderer, like USpSceneCaptureComponent2D
// does when USpSceneCaptureComponent2D::bUseSpLightingOnly is set, so users can inspect SpLightingOnly rendering in the
// editor. While the visualizer is initialized, it handles the viewport views of its world, see ViewportViewFilter. It
// enables the LightingOnlyOverride show flag and disables the Translucency show flag in these views, like USpSceneCaptureComponent2D
// requires for SpLightingOnly rendering. It also sets r.SSS.Checkerboard=0 while it is initialized, see Initialize().
//

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpLightingOnlyRendererVisualizer : public AActor
{
    GENERATED_BODY()

public:
    ASpLightingOnlyRendererVisualizer();
    ~ASpLightingOnlyRendererVisualizer() override;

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

    // TSpSceneViewExtension handler interface
    void setupView(FSceneViewFamily& view_family, FSceneView& view);
    void postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    FSpLightingOnlyRenderSettings LightingOnlyRenderSettings;

private:

    // Render-thread state that can change every tick, see Tick(...).
    struct DynamicRenderState_RenderThread
    {
        bool initialized_ = false;
        SpLightingOnlyRenderState sp_lighting_only_render_state_;
    };

    UPROPERTY(VisibleAnywhere, Category="SPEAR")
    bool bIsInitialized = false;

    bool request_reinitialize_ = false;
    bool initialized_ = false;

    // Console variable that Initialize() sets, see Initialize(). Only accessed on the game thread.
    ScopedConsoleVariable scoped_console_variable_;

    TSharedPtr<TSpSceneViewExtension<ViewportViewFilter, ASpLightingOnlyRendererVisualizer>, ESPMode::ThreadSafe> scene_view_extension_ = nullptr;
    DynamicRenderState_RenderThread dynamic_render_state_rt_;
};
