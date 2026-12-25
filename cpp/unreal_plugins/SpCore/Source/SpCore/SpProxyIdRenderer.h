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

#include "SpCore/SpResolveToOpaqueRenderer.h"

#include "SpProxyIdRenderer.generated.h"

class FRDGBuilder;
class FRHICommandListBase;
class FSceneView;
class UPrimitiveComponent;
struct FPostProcessingInputs;
struct FRenderTargetBindingSlots;
struct ProxyMeshComponentData;

// Describes how to resolve the proxy IDs of show-only components. The opacity thresholds in FSpResolveToOpaqueRenderSettingsBase
// decide which translucent pixels get the proxy ID of a translucent hair card or show-only mesh component, rather than
// the proxy ID of whatever is behind it, and the Translucency show flag must be disabled, see SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
USTRUCT(BlueprintType)
struct SPCORE_API FSpProxyIdRenderSettings : public FSpResolveToOpaqueRenderSettingsBase
{
    GENERATED_BODY()

    // When rendering proxy IDs, each hair pixel gets the proxy ID of the hair group that covers the largest fraction of
    // the pixel. If that fraction is less than this threshold, the pixel gets the proxy ID of whatever is behind the
    // hair instead. Coverage is in [0, 1], and a threshold of 0 keeps every hair pixel, see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float HairCoverageThreshold = 0.0f;
};

// The materials that each of SpProxyIdRenderer's mesh passes draws. Opaque and masked materials are drawn before hair
// strands, and translucent materials are drawn after hair strands, like Unreal's renderer does, see SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
enum class SpProxyIdDrawMode
{
    OpaqueAndMasked = 0,
    Translucent     = 1
};

// Describes how to draw the proxy IDs of a mesh component that doesn't get a proxy component, see ProxyMeshComponentManager::createProxyIds(...)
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
    // Set by SpProxyIdRenderer::updateSpProxyIdRenderState_RenderThread(...). mesh_proxy_ids_buffer_ is a GPU copy of
    // show_only_components_desc_.mesh_proxy_ids_.
    FSpProxyIdRenderSettings render_settings_;
    ShowOnlyComponentsDesc show_only_components_desc_;
    FReadBuffer mesh_proxy_ids_buffer_;

    //
    // Used internally by SpProxyIdRenderer. Not set by SpProxyIdRenderer::updateSpProxyIdRenderState_RenderThread(...).
    //

    // Stores a copy of scene color from before hair strands are composited into it for each view, see SpProxyIdRenderer::postRenderBasePassDeferred_RenderThread(...).
    SpResolveToOpaqueRenderState sp_resolve_to_opaque_render_state_;

    // The materials that the next mesh pass draws. Set before each call to SpProxyIdRenderer::overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...)
    // and SpProxyIdRenderer::overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...).
    SpProxyIdDrawMode draw_mode_ = SpProxyIdDrawMode::OpaqueAndMasked;

    // The scene color and scene depth that the next pass draws into. These are RDG textures, which are only valid while
    // the current frame's render graph is being built, so they are set before each call to SpProxyIdRenderer::overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...),
    // SpProxyIdRenderer::overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...), and SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...),
    // and reset to nullptr afterwards. scene_depth_ isn't used by overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    FRDGTextureRef scene_color_ = nullptr;
    FRDGTextureRef scene_depth_ = nullptr;
};

class SpProxyIdRenderer : public SpResolveToOpaqueRenderer
{
public:
    SpProxyIdRenderer() = delete;
    ~SpProxyIdRenderer() = delete;

    //
    // Show-only component rendering. Grooms and non-Nanite mesh components don't get proxy geometry, so we render them
    // and draw their proxy IDs over them, see ProxyMeshComponentManager::createProxyIds(...). In the render-thread
    // functions below, sp_proxy_id_render_state contains the proxy IDs of each of these components, see USpSceneCaptureComponent2D::UpdateSceneCaptureContents(...).
    // ASpProxyIdsComponentManagerVisualizer uses the same functions to draw random colors in the viewport, so in this
    // case, sp_proxy_id_render_state contains random colors encoded as proxy IDs. Mesh components that aren't in sp_proxy_id_render_state
    // are left as the renderer drew them, and hair groups that aren't in sp_proxy_id_render_state are drawn with the
    // reserved ID.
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
        SpProxyIdRenderState& sp_proxy_id_render_state);

private:

    // Called by postRenderBasePassDeferred_RenderThread(...), after SpResolveToOpaqueRenderer::storePreHairStrandBuffer_RenderThread(...)
    // stores a copy of scene color, before Unreal's renderer composites hair strands into scene color.
    //
    // Goal: let overwriteSceneColorWithHairStrandProxyIds_RenderThread(...) give hair strand pixels whose coverage is
    // less than sp_proxy_id_render_state.render_settings_.HairCoverageThreshold the proxy ID of whatever is behind the
    // hair. Proxy components already draw their proxy IDs in the base pass, but show-only meshes, hair cards, and hair
    // meshes are lit like any other geometry, so we overwrite the stored copy of scene color with their proxy IDs.
    // Translucent geometry is drawn after hair strands, so it doesn't belong in the stored copy.
    //
    // Preconditions: render_targets contains scene depth, which contains the opaque and masked surfaces that Unreal's
    // base pass drew. sp_proxy_id_render_state.sp_resolve_to_opaque_render_state_ contains a copy of scene color for
    // view, see SpResolveToOpaqueRenderer::storePreHairStrandBuffer_RenderThread(...).
    //
    // Postconditions: the stored copy of scene color contains the proxy IDs of the opaque and masked show-only meshes,
    // hair cards, and hair meshes, see overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...) and overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...).
    // Scene color and scene depth are unchanged.

    static void overwritePreHairStrandSceneColorWithOpaqueShowOnlyComponentProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FRenderTargetBindingSlots& render_targets,
        SpProxyIdRenderState& sp_proxy_id_render_state);

    // Called before post-processing, in the same FRDGBuilder as postRenderBasePassDeferred_RenderThread(...).
    //
    // Goal: overwrite every pixel of each show-only component in sp_proxy_id_render_state with its proxy ID. Unreal's
    // renderer drew these components with their own lit materials, so we draw them again, in the same order as Unreal's
    // renderer: opaque and masked show-only meshes, hair cards, and hair meshes, then hair strands, which overwrite
    // opaque and masked geometry behind them, then translucent show-only meshes, hair cards, and hair meshes, which
    // overwrite hair strands behind them.
    //
    // Preconditions: inputs contains scene color and scene depth, which contain everything that Unreal's renderer drew
    // before post-processing, including hair strands. If sp_proxy_id_render_state.render_settings_.HairCoverageThreshold
    // is greater than 0 and view contains hair strands, postRenderBasePassDeferred_RenderThread(...) has stored a copy
    // of scene color for view. If view is a scene capture that contains translucent show-only meshes, hair cards, or
    // hair meshes, the Translucency show flag is disabled in the view, so Unreal's renderer didn't blend them into the
    // proxy IDs behind them.
    //
    // Postconditions: every pixel where a show-only component in sp_proxy_id_render_state is visible contains that
    // component's proxy ID, with the exceptions described in overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...),
    // overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...), and overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    // Scene depth is unchanged, because translucent geometry writes its depth to a copy of scene depth.

    static void overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FPostProcessingInputs& inputs,
        SpProxyIdRenderState& sp_proxy_id_render_state);

    // Called by overwritePreHairStrandSceneColorWithOpaqueShowOnlyComponentProxyIds_RenderThread(...) and overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
    //
    // Goal: overwrite sp_proxy_id_render_state.scene_color_ with the proxy IDs of the show-only meshes that are visible
    // in view. We draw each mesh with its own material, so pixels that the material discards are discarded, and
    // vertices are offset exactly like the base pass offsets them.
    //
    // Preconditions: if sp_proxy_id_render_state.draw_mode_ is OpaqueAndMasked, sp_proxy_id_render_state.scene_depth_
    // contains the depth that the base pass wrote for opaque and masked show-only meshes. If sp_proxy_id_render_state.draw_mode_
    // is Translucent, sp_proxy_id_render_state.scene_depth_ is a copy of scene depth that includes the depth of hair
    // strands, which we write to.
    //
    // Postconditions: if sp_proxy_id_render_state.draw_mode_ is OpaqueAndMasked, every pixel where an opaque or masked
    // show-only mesh passes the depth test against sp_proxy_id_render_state.scene_depth_, i.e., where the base pass
    // drew it, contains its proxy ID. If sp_proxy_id_render_state.draw_mode_ is Translucent, every pixel where a
    // translucent show-only mesh passes the depth test and its opacity is greater than sp_proxy_id_render_state.render_settings_.TranslucentOpacityThreshold
    // contains its proxy ID, and sp_proxy_id_render_state.scene_depth_ contains its depth, so overlapping translucent
    // geometry is resolved in depth order. In both cases, meshes are moved towards the camera by the depth biases, see FSpResolveToOpaqueRenderSettingsBase::DepthBias
    // and FSpResolveToOpaqueRenderSettingsBase::SlopeScaledDepthBias. Every other pixel is unchanged. See SpCore/Shaders/SpOverwriteSceneColorWithMeshProxyIds.usf.

    static void overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpProxyIdRenderState& sp_proxy_id_render_state);

    // Called by overwritePreHairStrandSceneColorWithOpaqueShowOnlyComponentProxyIds_RenderThread(...) and overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
    // If sp_proxy_id_render_state.draw_mode_ is OpaqueAndMasked, we must be called before overwriteSceneColorWithHairStrandProxyIds_RenderThread(...),
    // so hair strands in front of opaque and masked hair cards overwrite them. If sp_proxy_id_render_state.draw_mode_
    // is Translucent, we must be called after overwriteSceneColorWithHairStrandProxyIds_RenderThread(...), because
    // Unreal's renderer draws translucent hair cards after hair strands.
    //
    // Goal: overwrite sp_proxy_id_render_state.scene_color_ with the proxy IDs of the hair cards and hair meshes, i.e.,
    // the lower LODs of each groom, that are visible in view, using the proxy ID of each hair group.
    //
    // Preconditions: same as overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...), but for hair cards and hair
    // meshes.
    //
    // Postconditions: same as overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...), but for hair cards and
    // hair meshes, and using sp_proxy_id_render_state.render_settings_.HairOpacityThreshold instead of the translucent
    // opacity threshold. Hair groups that aren't in sp_proxy_id_render_state contain the reserved ID. See SpCore/Shaders/SpOverwriteSceneColorWithMeshProxyIds.usf.

    static void overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpProxyIdRenderState& sp_proxy_id_render_state);

    // Called by overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...), after opaque and masked
    // show-only meshes, hair cards, and hair meshes, and before translucent ones.
    //
    // Goal: overwrite sp_proxy_id_render_state.scene_color_ with the proxy IDs of the hair strands that are visible in
    // view.
    //
    // Preconditions: sp_proxy_id_render_state.scene_color_ contains the proxy IDs of the opaque and masked geometry
    // behind the hair strands. If sp_proxy_id_render_state.render_settings_.HairCoverageThreshold is greater than 0,
    // postRenderBasePassDeferred_RenderThread(...) has stored a copy of scene color for view.
    //
    // Postconditions: each hair pixel contains the proxy ID of the hair group that covers the largest fraction of the
    // pixel. If that fraction is less than the coverage threshold, the pixel contains the value from the stored copy of
    // scene color instead, i.e., the proxy ID of whatever is behind the hair. Hair groups that aren't in sp_proxy_id_render_state
    // contain the reserved ID. Every other pixel is unchanged. See SpCore/Shaders/SpOverwriteSceneColorWithHairStrandProxyIds.usf.

    static void overwriteSceneColorWithHairStrandProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpProxyIdRenderState& sp_proxy_id_render_state);

    // Returns the material slot index that each section of each LOD of component is drawn with, so overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...)
    // can map a mesh batch (LOD, section) to the material slot whose proxy IDs it should draw. component must be a UStaticMeshComponent
    // or a USkeletalMeshComponent.
    static std::vector<std::vector<int32_t>> getLodSectionMaterialSlots(UPrimitiveComponent* component);

    // Returns true if view contains translucent show-only meshes or translucent hair cards respectively, so overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...)
    // can skip its translucent passes, including their depth copy, if there is nothing to draw.
    static bool hasTranslucentShowOnlyMeshes_RenderThread(const FSceneView& view, const SpProxyIdRenderState& sp_proxy_id_render_state);
    static bool hasTranslucentHairCards_RenderThread(const FSceneView& view);
};
