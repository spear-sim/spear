//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // int32_t, uint32_t

#include <map>
#include <vector>

#include <HAL/Platform.h>         // SPCORE_API
#include <RenderGraphFwd.h>       // FRDGTextureRef
#include <RHIUtilities.h>         // FReadBuffer
#include <UObject/ObjectMacros.h> // GENERATED_BODY, UPROPERTY, USTRUCT

#include "SpProxyIdRenderer.generated.h"

class FRDGBuilder;
class FRHICommandListBase;
class FSceneView;
class UPrimitiveComponent;
struct FPostProcessingInputs;
struct FRenderTargetBindingSlots;
struct ProxyMeshComponentData;

// Describes how to resolve the proxy IDs of show-only components. If skip_unmapped_hair_groups_ is false, hair groups
// that aren't in our show-only components are drawn with the reserved ID, which we treat as an error downstream.
// Otherwise, they are left as Unreal's renderer drew them, e.g., in the viewport, where grooms that ASpProxyIdsComponentManagerVisualizer
// ignores are rendered normally.
USTRUCT(BlueprintType)
struct SPCORE_API FSpProxyIdRenderSettings
{
    GENERATED_BODY()

    // When rendering proxy IDs, each hair pixel gets the proxy ID of the hair group that covers the largest fraction of
    // the pixel. If that fraction is less than this threshold, the pixel gets the proxy ID of whatever is behind the
    // hair instead. Coverage is in [0, 1], and a threshold of 0 keeps every hair pixel, see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float HairCoverageThreshold = 0.0f;

    // When rendering proxy IDs, each pixel of a translucent hair card gets the hair card's proxy ID if the hair card's
    // opacity is greater than this threshold. Otherwise, the pixel gets the proxy ID of whatever is behind the hair
    // card. Opacity is in [0, 1], see SpProxyIdRenderer::overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float HairOpacityThreshold = 0.0f;

    // When rendering proxy IDs, each pixel of a translucent show-only mesh component gets the component's proxy ID if
    // the component's opacity is greater than this threshold. Otherwise, the pixel gets the proxy ID of whatever is
    // behind the component. Opacity is in [0, 1]. The Translucency show flag must be disabled, see SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float TranslucentOpacityThreshold = 0.0f;

    // When rendering proxy IDs, opaque and masked hair cards and show-only mesh components are depth-tested against the
    // depth that the base pass wrote for them. We compute our vertex positions exactly like the base pass does, so our
    // depth should match the base pass depth exactly, like UE's base pass matches its depth prepass. If our depth ever
    // differs by a rounding error, isolated pixels fail the depth test, and this bias can be used as a fallback. It
    // moves geometry towards the camera by this fraction of its distance to the camera, see SpProxyIdRenderer::overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0))
    float DepthBias = 0.0f;

    // Rounding errors are larger for geometry that is nearly edge-on to the camera, so this bias additionally moves
    // geometry towards the camera by this multiple of its change in device depth between neighboring pixels. Larger
    // values eliminate more stray pixels, but also let geometry win the depth test against surfaces that are very
    // slightly in front of it, see SpProxyIdRenderer::overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0))
    float SlopeScaledDepthBias = 0.0f;

    // Not a UPROPERTY, because it's set by the owner of these settings, see USpSceneCaptureComponent2D and ASpProxyIdsComponentManagerVisualizer.
    bool skip_unmapped_hair_groups_ = false;

    // Only used internally by SpProxyIdRenderer, see SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
    bool draw_opaque_      = false;
    bool draw_translucent_ = false;
};

// Describes how to draw the proxy IDs of a mesh component that doesn't get a proxy component, see ProxyMeshComponentManager::createProxyComponents(...)
// for mesh components.
struct ShowOnlyMeshDesc
{
    std::vector<std::vector<int32_t>> lod_section_material_slots_; // material slot index that each mesh section is drawn with, so SpProxyIdRenderer can map a mesh batch (LOD, section) to the material slot whose proxy IDs it should draw
    std::vector<uint32_t> material_slot_proxy_ids_offsets_;        // offset into ShowOnlyComponentsDesc::mesh_proxy_ids_ for each material slot
    std::vector<uint32_t> material_slot_num_proxy_ids_;            // 1 if all instances share a proxy ID, otherwise one proxy ID for each instance in render order
};

// Describes how to draw the proxy IDs of every component that doesn't get a proxy component, i.e., grooms and
// non-Nanite mesh components, see SpProxyIdRenderer::getShowOnlyComponentsDesc(...).
struct ShowOnlyComponentsDesc
{
    std::map<uint32_t, std::vector<uint32_t>> prim_id_to_hair_group_proxy_ids_; // keyed by FPrimitiveComponentId, the proxy ID for each hair group of each groom, where the proxy ID for hair group i is at index i
    std::map<uint32_t, ShowOnlyMeshDesc> prim_id_to_show_only_mesh_desc_;       // keyed by FPrimitiveComponentId
    std::vector<uint32_t> mesh_proxy_ids_;                                      // mesh_proxy_ids_[0] is always the reserved ID, so our proxy ID buffer is never empty
};

struct SpProxyIdRenderState
{
    ShowOnlyComponentsDesc show_only_components_desc_;
    FReadBuffer mesh_proxy_ids_buffer_;
    FSpProxyIdRenderSettings sp_proxy_id_render_settings_;

    // A copy of scene color from before hair strands are composited into it for each view, see SpProxyIdRenderer::storePreHairStrandsSceneColor_RenderThread(...).
    // Each copy belongs to the FRDGBuilder that created it, so it is removed when that FRDGBuilder executes.
    std::map<const FSceneView*, FRDGTextureRef> pre_hair_strands_scene_colors_;
};

class SpProxyIdRenderer
{
public:
    SpProxyIdRenderer() = delete;
    ~SpProxyIdRenderer() = delete;

    //
    // Show-only component rendering. Grooms and non-Nanite mesh components don't get proxy components, so we render
    // them directly and draw their proxy IDs over them, see ProxyMeshComponentManager::createProxyComponents(...). In
    // the render-thread functions below, sp_proxy_id_render_state contains the proxy IDs of each of these components,
    // see USpSceneCaptureComponent2D::UpdateSceneCaptureContents(...). ASpProxyIdsComponentManagerVisualizer uses the
    // same functions to draw random colors in the viewport, so in this case, sp_proxy_id_render_state contains random
    // colors encoded as proxy IDs. Mesh components that aren't in sp_proxy_id_render_state are always left as the
    // renderer drew them, and hair groups that aren't in sp_proxy_id_render_state are handled as described in FSpProxyIdRenderSettings.
    //

    static ShowOnlyComponentsDesc getShowOnlyComponentsDesc(const std::map<uint32_t, ProxyMeshComponentData>& show_only_components);

    static void updateSpProxyIdRenderState_RenderThread(
        FRHICommandListBase& rhi_command_list,
        SpProxyIdRenderState& sp_proxy_id_render_state,
        ShowOnlyComponentsDesc&& show_only_components_desc,
        const FSpProxyIdRenderSettings& sp_proxy_id_render_settings);

    static void postRenderBasePassDeferred_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FRenderTargetBindingSlots& render_targets,
        SpProxyIdRenderState& sp_proxy_id_render_state);

    static void prePostProcessPass_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FPostProcessingInputs& inputs,
        const SpProxyIdRenderState& sp_proxy_id_render_state);

private:

    // Called after the base pass, before Unreal's renderer composites hair strands into scene color.
    //
    // Goal: let overwriteSceneColorWithHairStrandProxyIds_RenderThread(...) give hair strand pixels whose coverage is
    // less than sp_proxy_id_render_state.sp_proxy_id_render_settings_.HairCoverageThreshold the proxy ID of whatever is
    // behind the hair. By the time it is called, Unreal's renderer has already composited hair strands into scene
    // color, so we store a copy of scene color from before that happens. Proxy components already draw their proxy IDs
    // in the base pass, but show-only meshes, hair cards, and hair meshes are lit like any other geometry, so we
    // overwrite our copy with their proxy IDs. Translucent geometry is drawn after hair strands, so it doesn't belong
    // in our copy.
    //
    // Preconditions: render_targets contains scene color and scene depth, which contain the opaque and masked surfaces
    // that Unreal's base pass drew.
    //
    // Postconditions: if the coverage threshold is greater than 0 and view contains hair strands, sp_proxy_id_render_state.pre_hair_strands_scene_colors_
    // contains a copy of scene color for view, overwritten with the proxy IDs of the opaque and masked show-only
    // meshes, hair cards, and hair meshes, see overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...) and overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...).
    // The copy belongs to graph_builder, so it is removed when graph_builder executes. Scene color and scene depth are
    // unchanged.

    static void storePreHairStrandsSceneColor_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FRenderTargetBindingSlots& render_targets,
        SpProxyIdRenderState& sp_proxy_id_render_state);

    // Called before post-processing, in the same FRDGBuilder as storePreHairStrandsSceneColor_RenderThread(...).
    //
    // Goal: overwrite every pixel of each show-only component in sp_proxy_id_render_state with its proxy ID. Unreal's
    // renderer drew these components with their own lit materials, so we draw them again, in the same order as Unreal's
    // renderer: opaque and masked show-only meshes, hair cards, and hair meshes, then hair strands, which overwrite
    // opaque and masked geometry behind them, then translucent show-only meshes, hair cards, and hair meshes, which
    // overwrite hair strands behind them.
    //
    // Preconditions: inputs contains scene color and scene depth, which contain everything that Unreal's renderer drew
    // before post-processing, including hair strands. If sp_proxy_id_render_state.sp_proxy_id_render_settings_.HairCoverageThreshold
    // is greater than 0 and view contains hair strands, storePreHairStrandsSceneColor_RenderThread(...) has stored a
    // copy of scene color for view. If view is a scene capture that contains translucent show-only meshes, hair cards,
    // or hair meshes, the Translucency show flag is disabled in the view, so Unreal's renderer didn't blend them into
    // the proxy IDs behind them.
    //
    // Postconditions: every pixel where a show-only component in sp_proxy_id_render_state is visible contains that
    // component's proxy ID, with the exceptions described in overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...),
    // overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...), and overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    // Scene depth is unchanged, because translucent geometry writes its depth to a copy of scene depth.

    static void overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FPostProcessingInputs& inputs,
        const SpProxyIdRenderState& sp_proxy_id_render_state);

    // Called by storePreHairStrandsSceneColor_RenderThread(...) and overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
    //
    // Goal: overwrite scene_color with the proxy IDs of the show-only meshes that are visible in view. We draw each
    // mesh with its own material, so pixels that the material discards are discarded, and vertices are offset exactly
    // like the base pass offsets them.
    //
    // Preconditions: we read our settings from sp_proxy_id_render_settings instead of sp_proxy_id_render_state, and
    // exactly one of draw_opaque_ and draw_translucent_ is true. If draw_opaque_ is true, scene_depth contains the
    // depth that the base pass wrote for opaque and masked show-only meshes. If draw_translucent_ is true, scene_depth
    // is a copy of scene depth that includes the depth of hair strands, which we write to.
    //
    // Postconditions: if draw_opaque_ is true, every pixel where an opaque or masked show-only mesh passes the depth
    // test against scene_depth, i.e., where the base pass drew it, contains its proxy ID. If draw_translucent_ is true,
    // every pixel where a translucent show-only mesh passes the depth test and its opacity is greater than sp_proxy_id_render_settings.TranslucentOpacityThreshold
    // contains its proxy ID, and scene_depth contains its depth, so overlapping translucent geometry is resolved in
    // depth order. In both cases, meshes are moved towards the camera by the depth biases, see FSpProxyIdRenderSettings::DepthBias
    // and FSpProxyIdRenderSettings::SlopeScaledDepthBias. Every other pixel is unchanged. See SpCore/Shaders/SpOverwriteSceneColorWithMeshProxyIds.usf.

    static void overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpProxyIdRenderState& sp_proxy_id_render_state,
        const FSpProxyIdRenderSettings& sp_proxy_id_render_settings,
        FRDGTextureRef scene_color,
        FRDGTextureRef scene_depth);

    // Called by storePreHairStrandsSceneColor_RenderThread(...) and overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
    // If draw_opaque_ is true, we must be called before overwriteSceneColorWithHairStrandProxyIds_RenderThread(...), so
    // hair strands in front of opaque and masked hair cards overwrite them. If draw_translucent_ is true, we must be
    // called after overwriteSceneColorWithHairStrandProxyIds_RenderThread(...), because Unreal's renderer draws
    // translucent hair cards after hair strands.
    //
    // Goal: overwrite scene_color with the proxy IDs of the hair cards and hair meshes, i.e., the lower LODs of each
    // groom, that are visible in view, using the proxy ID of each hair group.
    //
    // Preconditions: same as overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...), but for hair cards and hair
    // meshes.
    //
    // Postconditions: same as overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...), but for hair cards and
    // hair meshes, and using sp_proxy_id_render_settings.HairOpacityThreshold instead of the translucent opacity
    // threshold. Hair groups that aren't in sp_proxy_id_render_state contain the reserved ID, or are unchanged if sp_proxy_id_render_settings.skip_unmapped_hair_groups_
    // is true. See SpCore/Shaders/SpOverwriteSceneColorWithMeshProxyIds.usf.

    static void overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpProxyIdRenderState& sp_proxy_id_render_state,
        const FSpProxyIdRenderSettings& sp_proxy_id_render_settings,
        FRDGTextureRef scene_color,
        FRDGTextureRef scene_depth);

    // Called by overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...), after opaque and masked
    // show-only meshes, hair cards, and hair meshes, and before translucent ones.
    //
    // Goal: overwrite scene_color with the proxy IDs of the hair strands that are visible in view.
    //
    // Preconditions: scene_color contains the proxy IDs of the opaque and masked geometry behind the hair strands. If sp_proxy_id_render_state.sp_proxy_id_render_settings_.HairCoverageThreshold
    // is greater than 0, storePreHairStrandsSceneColor_RenderThread(...) has stored a copy of scene color for view.
    //
    // Postconditions: each hair pixel contains the proxy ID of the hair group that covers the largest fraction of the
    // pixel. If that fraction is less than the coverage threshold, the pixel contains the value from the stored copy of
    // scene color instead, i.e., the proxy ID of whatever is behind the hair. Hair groups that aren't in sp_proxy_id_render_state
    // contain the reserved ID, or are unchanged if sp_proxy_id_render_state.sp_proxy_id_render_settings_.skip_unmapped_hair_groups_
    // is true. Every other pixel is unchanged. See SpCore/Shaders/SpOverwriteSceneColorWithHairStrandProxyIds.usf.

    static void overwriteSceneColorWithHairStrandProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpProxyIdRenderState& sp_proxy_id_render_state,
        FRDGTextureRef scene_color);

    // Returns the material slot index that each section of each LOD of component is drawn with, so overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...)
    // can map a mesh batch (LOD, section) to the material slot whose proxy IDs it should draw. component must be a UStaticMeshComponent
    // or a USkeletalMeshComponent.
    static std::vector<std::vector<int32_t>> getLodSectionMaterialSlots(UPrimitiveComponent* component);

    // Returns true if view contains hair strands. This is known after visibility has been computed, i.e., before the
    // base pass, so it can be used to avoid work that is only needed for hair strands.
    static bool hasHairStrands_RenderThread(const FSceneView& view);

    // Returns true if view contains translucent show-only meshes or translucent hair cards respectively, so overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...)
    // can skip its translucent passes, including their depth copy, if there is nothing to draw.
    static bool hasTranslucentShowOnlyMeshes_RenderThread(const FSceneView& view, const SpProxyIdRenderState& sp_proxy_id_render_state);
    static bool hasTranslucentHairCards_RenderThread(const FSceneView& view);
};
