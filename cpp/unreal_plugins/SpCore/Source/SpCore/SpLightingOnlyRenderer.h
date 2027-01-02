//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Engine/EngineTypes.h>    // EEndPlayReason
#include <HAL/Platform.h>          // SPCORE_API
#include <SceneView.h>             // FSceneView, FSceneViewFamily
#include <ShaderParameterMacros.h> // FRenderTargetBindingSlots
#include <UObject/ObjectMacros.h>  // GENERATED_BODY, UCLASS, UPROPERTY, USTRUCT

#include "SpCore/ScopedConsoleVariable.h"
#include "SpCore/SpRendererVisualizer.h"
#include "SpCore/SpResolveToOpaqueRenderer.h"

#include "SpLightingOnlyRenderer.generated.h"

class FRDGBuilder;
class FRHICommandListBase;

// SpLightingOnlyRenderer draws translucent surfaces into the GBuffer as opaque lit surfaces, so translucent pixels
// that are discarded by the opacity thresholds in FSpResolveToOpaqueRenderSettingsBase are lit as the surfaces behind
// them instead. The Translucency show flag must be disabled in the view, see SpLightingOnlyRenderer::postRenderBasePassDeferred_RenderThread(...).
//
// Unlike FSpResolveToOpaqueRenderSettings, there is no HairCoverageThreshold, i.e., hair strands aren't resolved.
// Unreal's renderer lights hair strands in a separate pass that writes directly into scene color, rather than lighting
// them from the GBuffer like other surfaces. So restoring the GBuffer from before hair strands were composited into it
// wouldn't remove hair strands from the lit image, see SpResolveToOpaqueRenderer::resolveHairStrandsToOpaque_RenderThread(...).
USTRUCT(BlueprintType)
struct SPCORE_API FSpLightingOnlyRenderSettings : public FSpResolveToOpaqueRenderSettingsBase
{
    GENERATED_BODY()

    // If this is set to true, SpLightingOnlyRenderer keeps material AO, otherwise it removes material AO if it is
    // possible to do so. Material AO can only be removed if the GBuffer stores it separately, e.g., not if static
    // lighting is allowed, in which case it is always kept, see SpCore/Shaders/SpOverwriteGBufferMaterialsWithLightingOnlyMaterial.usf.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool bKeepMaterialAO = false;
};

struct SpLightingOnlyRenderState
{
    // Set by SpLightingOnlyRenderer::updateSpLightingOnlyRenderState_RenderThread(...).
    FSpLightingOnlyRenderSettings render_settings_;

    // Used internally for drawing translucent surfaces into the GBuffer with SpResolveToOpaqueRenderer, see
    // SpLightingOnlyRenderer::updateSpLightingOnlyRenderState_RenderThread(...).
    SpResolveToOpaqueRenderState sp_resolve_to_opaque_render_state_;
};

class SpLightingOnlyRenderer : public SpResolveToOpaqueRenderer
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

    // Called after SpResolveToOpaqueRenderer::resolveTranslucentSurfacesToOpaque_RenderThread(...), which draws
    // translucent surfaces into the GBuffer as if they were opaque, so the deferred lighting passes light them like
    // opaque surfaces. Otherwise, Unreal's renderer would light them in a separate forward pass, with different lighting
    // than opaque surfaces, and blend them with the surfaces behind them, see postRenderBasePassDeferred_RenderThread(...).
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
    // Preconditions: the GBuffer contains every surface that will be lit, including the translucent surfaces that resolveTranslucentSurfacesToOpaque_RenderThread(...)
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
// does when USpSceneCaptureComponent2D::bUseSpLightingOnlyRendering is set, see ASpRendererVisualizer. It enables the
// LightingOnlyOverride show flag and disables the Translucency show flag in the viewport views, like
// USpSceneCaptureComponent2D requires for SpLightingOnly rendering, and it sets r.SSS.Checkerboard=0, see
// updateRenderState(). If ASpRendererVisualizer::bEnableSpRendering is set to false, it only enables the
// LightingOnlyOverride show flag, so the viewport shows Unreal's unmodified lighting-only rendering, for comparison.
//

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpLightingOnlyRendererVisualizer : public ASpRendererVisualizer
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

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    FSpLightingOnlyRenderSettings LightingOnlyRenderSettings;

protected:

    // ASpRendererVisualizer interface
    void terminateImpl() override;
    void updateRenderState() override;
    void resetRenderState_RenderThread() override;
    void setupViewImpl(FSceneViewFamily& view_family, FSceneView& view) override;
    void postRenderBasePassDeferredImpl_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets) override;

private:

    // Console variable that updateRenderState() sets. Only accessed on the game thread.
    ScopedConsoleVariable scoped_console_variable_;

    // Only accessed on the render thread.
    SpLightingOnlyRenderState sp_lighting_only_render_state_rt_;
};
