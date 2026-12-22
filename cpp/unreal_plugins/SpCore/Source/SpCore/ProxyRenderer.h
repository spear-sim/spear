//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // uint32_t

#include <map>
#include <vector>

#include <RenderGraphFwd.h> // FRDGTextureRef

class FRDGBuilder;
class FSceneInterface;
class FSceneView;
class USceneCaptureComponent2D;
struct FPostProcessingInputs;
struct FRenderTargetBindingSlots;

class ProxyRenderer
{
public:
    ProxyRenderer() = delete;
    ~ProxyRenderer() = delete;

    #if WITH_EDITOR // defined in an auto-generated header
        static void renderHitProxies(
            USceneCaptureComponent2D* scene_capture_component,
            FSceneInterface* scene);
    #endif

    //
    // Hair rendering. Grooms don't get proxy components, so we draw each hair group's proxy ID over the rendered hair,
    // see ProxyMeshComponentManager::createProxyComponents(...) for UGroomComponent. In all of the following functions,
    // prim_id_to_proxy_ids maps each groom's FPrimitiveComponentId to the proxy ID for each of its hair groups, where
    // the proxy ID for hair group i is at index i, see USpSceneCaptureComponent2D::UpdateSceneCaptureContents(...).
    // ASpProxyIdsVisualizerComponentManager uses the same functions to draw a random color for each hair group in the
    // viewport, so in this case, prim_id_to_proxy_ids contains random colors encoded as proxy IDs. If
    // skip_unmapped_hair_groups is false, hair groups that aren't in prim_id_to_proxy_ids are drawn with the reserved
    // ID, which we treat as an error downstream. Otherwise, they are left as the renderer drew them, e.g., in the
    // viewport, where grooms that the visualizer ignores are rendered normally.
    //

    // Called after the base pass, before the renderer composites hair strands into scene color. If coverage_threshold
    // is greater than 0 and view contains hair strands, returns a copy of scene color with opaque and masked hair cards
    // drawn into it, which must be passed to renderHairAsSpProxyIds_RenderThread(...) in the same FRDGBuilder.
    // Otherwise, returns nullptr. See renderHairAsSpProxyIds_RenderThread(...) for the remaining parameters.
    static FRDGTextureRef renderPreHairSceneColor_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FRenderTargetBindingSlots& render_targets,
        const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids,
        bool skip_unmapped_hair_groups,
        float coverage_threshold,
        float opacity_threshold,
        float depth_bias,
        float slope_scaled_depth_bias);

    // Called before post-processing. Draws hair strands, hair cards, and hair meshes into scene color, in the same order
    // as the renderer. Hair strand pixels whose coverage is less than coverage_threshold get their color from
    // pre_hair_scene_color instead, see USpSceneCaptureComponent2D::HairProxyIdCoverageThreshold. Translucent hair card
    // pixels whose opacity is less than or equal to opacity_threshold are discarded, see
    // USpSceneCaptureComponent2D::HairProxyIdOpacityThreshold. Hair cards are moved towards the camera by depth_bias and
    // slope_scaled_depth_bias, see USpSceneCaptureComponent2D::HairProxyIdDepthBias and
    // USpSceneCaptureComponent2D::HairProxyIdSlopeScaledDepthBias.
    static void renderHairAsSpProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FPostProcessingInputs& inputs,
        const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids,
        bool skip_unmapped_hair_groups,
        float coverage_threshold,
        float opacity_threshold,
        float depth_bias,
        float slope_scaled_depth_bias,
        FRDGTextureRef pre_hair_scene_color);

private:

    // Returns true if view contains hair strands. This is known after visibility has been computed, i.e., before the
    // base pass, so it can be used to avoid work that is only needed for hair strands.
    static bool hasHairStrands_RenderThread(const FSceneView& view);

    // Hair pixels whose coverage is less than coverage_threshold get their color from pre_hair_scene_color instead,
    // which must be valid if coverage_threshold is greater than 0, see renderPreHairSceneColor_RenderThread(...).
    static void renderHairStrandsAsSpProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FPostProcessingInputs& inputs,
        const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids,
        bool skip_unmapped_hair_groups,
        float coverage_threshold,
        FRDGTextureRef pre_hair_scene_color);

    // Draws hair cards and hair meshes, i.e., the lower LODs of each groom, into scene_color, using the proxy ID for each
    // hair group. If translucent is false, we only draw opaque and
    // masked hair cards, which are depth-tested against scene_depth, so they are only drawn where the base pass drew
    // them. In this case, we must be called before renderHairStrandsAsSpProxyIds_RenderThread(...), so hair strands in
    // front of hair cards overwrite them. If translucent is true, we only draw translucent hair cards, which are
    // rendered after hair strands, so we must be called after renderHairStrandsAsSpProxyIds_RenderThread(...), and
    // scene_depth must include the depth of hair strands. Translucent hair card pixels whose opacity is less than or
    // equal to opacity_threshold are discarded, and the remaining pixels are depth-tested against each other using a
    // copy of scene_depth, so overlapping translucent hair cards are resolved in depth order. In both cases, hair cards
    // are moved towards the camera by depth_bias times their distance to the camera, plus slope_scaled_depth_bias times
    // their change in depth between neighboring pixels, so rounding errors don't cause them to fail the depth test where
    // the base pass drew them, see USpSceneCaptureComponent2D::HairProxyIdDepthBias and
    // USpSceneCaptureComponent2D::HairProxyIdSlopeScaledDepthBias.
    static void renderHairCardsAndMeshesAsSpProxyIds_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids,
        bool skip_unmapped_hair_groups,
        FRDGTextureRef scene_color,
        FRDGTextureRef scene_depth,
        bool translucent,
        float opacity_threshold,
        float depth_bias,
        float slope_scaled_depth_bias);
};
