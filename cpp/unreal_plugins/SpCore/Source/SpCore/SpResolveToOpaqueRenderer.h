//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // int32_t

#include <functional>
#include <map>
#include <set>
#include <string>

#include <Containers/EnumAsByte.h>     // TEnumAsByte
#include <Engine/EngineTypes.h>        // EEndPlayReason, EMaterialShadingModel, MSM_DefaultLit
#include <GlobalShader.h>              // DECLARE_GLOBAL_SHADER, FGlobalShader, FGlobalShaderPermutationParameters
#include <HAL/Platform.h>              // int32, SPCORE_API, uint32
#include <MaterialSceneTextureId.h>    // ESceneTextureId
#include <Math/Color.h>                // FLinearColor
#include <Math/IntPoint.h>             // FIntPoint
#include <Math/Vector2D.h>             // FVector2f
#include <RenderGraphFwd.h>            // FRDGTextureRef
#include <RHIAccess.h>                 // ERHIAccess
#include <SceneUniformBuffer.h>        // FSceneUniformParameters
#include <SceneView.h>                 // FViewShaderParameters
#include <ShaderParameterMacros.h>     // BEGIN_SHADER_PARAMETER_STRUCT, RDG_BUFFER_ACCESS, RENDER_TARGET_BINDING_SLOTS, SHADER_PARAMETER, SHADER_PARAMETER_RDG_BUFFER_SRV, SHADER_PARAMETER_RDG_UNIFORM_BUFFER, SHADER_PARAMETER_STRUCT_INCLUDE
#include <ShaderParameterStruct.h>     // SHADER_USE_PARAMETER_STRUCT
#include <SimpleMeshDrawCommandPass.h> // FInstanceCullingDrawParams
#include <UObject/ObjectMacros.h>      // GENERATED_BODY, UCLASS, UPROPERTY, USTRUCT
#include <UObject/ObjectPtr.h>         // TObjectPtr

#include "SpCore/ScopedConsoleVariable.h"
#include "SpCore/SpRendererVisualizer.h"

#include "SpResolveToOpaqueRenderer.generated.h"

class FMeshPassProcessor;
class FRDGBuilder;
class FRHIBlendState;
class FRHICommandListBase;
class FSceneView;
class FVertexFactoryType;
class UMaterialInstanceDynamic;
struct FPostProcessingInputs;
struct FShaderCompilerEnvironment;

// Settings that are shared by SpResolveToOpaqueRenderer and the renderers that derive from it (e.g.,
// SpLightingOnlyRenderer and SpProxyIdRenderer), which describe how translucent surfaces are resolved to opaque, and
// how hair cards and hair meshes are depth-tested against the depth that the base pass wrote for them.
USTRUCT(BlueprintType)
struct SPCORE_API FSpResolveToOpaqueRenderSettingsBase
{
    GENERATED_BODY()

    // Each pixel of a translucent hair card or hair mesh contains the hair card or hair mesh if its opacity is greater
    // than this threshold. Otherwise, the pixel contains whatever is behind it. Opacity is in [0, 1], see SpResolveToOpaqueRenderer::resolveTranslucentSurfacesToOpaque_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float HairOpacityThreshold = 0.0f;

    // Each pixel of every other translucent surface contains the surface if its opacity is greater than this threshold.
    // Otherwise, the pixel contains whatever is behind the surface. Opacity is in [0, 1], see SpResolveToOpaqueRenderer::resolveTranslucentSurfacesToOpaque_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float TranslucentOpacityThreshold = 0.0f;

    // Opaque and masked hair cards and hair meshes (and, in SpProxyIdRenderer, show-only mesh components) are
    // depth-tested against the depth that the base pass wrote for them. We compute our vertex positions exactly like the
    // base pass does, so our depth should match the base pass depth exactly, like UE's base pass matches its depth
    // prepass. If our depth ever differs by a rounding error, isolated pixels fail the depth test, and this bias can be
    // used as a fallback. It moves geometry towards the camera by this fraction of its distance to the camera, see
    // SpResolveToOpaqueRenderer::overwriteGBufferHairNormalsWithVertexNormals_RenderThread(...) and SpProxyIdRenderer::overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0))
    float DepthBias = 0.0f;

    // Rounding errors are larger for geometry that is nearly edge-on to the camera, so this bias additionally moves
    // geometry towards the camera by this multiple of its change in device depth between neighboring pixels. Larger
    // values eliminate more stray pixels, but also let geometry win the depth test against surfaces that are very
    // slightly in front of it, see DepthBias.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0))
    float SlopeScaledDepthBias = 0.0f;
};

// Describes how SpResolveToOpaqueRenderer resolves hair strands and translucent surfaces into scene depth and the
// GBuffer, so post-process materials that read scene textures see every fragment as opaque metadata.
USTRUCT(BlueprintType)
struct SPCORE_API FSpResolveToOpaqueRenderSettings : public FSpResolveToOpaqueRenderSettingsBase
{
    GENERATED_BODY()

    // Each hair strand pixel keeps the hair that Unreal's renderer composited into it if the fraction of the pixel
    // covered by hair is greater than or equal to this threshold. Otherwise, the pixel contains whatever is behind the
    // hair instead. Coverage is in [0, 1], and a threshold of 0 keeps every hair pixel, see SpResolveToOpaqueRenderer::resolveHairStrandsToOpaque_RenderThread(...).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(ClampMin=0.0, ClampMax=1.0))
    float HairCoverageThreshold = 0.0f;

    // Unreal's renderer only draws a translucent surface into custom depth and custom stencil if its primitive renders
    // custom depth and its material allows custom depth writes ("Allow Custom Depth Writes" in the material editor),
    // wherever its opacity is greater than the material's opacity mask clip value. We also draw these surfaces wherever
    // their opacity is greater than our opacity threshold, see FSpResolveToOpaqueRenderSettingsBase::HairOpacityThreshold
    // and FSpResolveToOpaqueRenderSettingsBase::TranslucentOpacityThreshold. If this is set to true, we also draw
    // translucent surfaces whose material doesn't allow custom depth writes, see SpResolveToOpaqueRenderer::drawTranslucentSurfacesIntoCustomDepth_RenderThread(...).
    // This only has an effect if custom depth is resolved, see bCanEditCustomDepthSettings.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(EditCondition="bCanEditCustomDepthSettings"))
    bool bForceAllowCustomDepthWrites = false;

    // Unreal's renderer never draws hair strands into custom depth and custom stencil. If this is set to true, we draw
    // every hair strand pixel that keeps the hair (see HairCoverageThreshold) into custom depth, and we write HairStrandsCustomStencilValue
    // into custom stencil, see SpResolveToOpaqueRenderer::drawHairStrandsIntoCustomDepth_RenderThread(...). This only
    // has an effect if custom depth is resolved, see bCanEditCustomDepthSettings.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(EditCondition="bCanEditCustomDepthSettings"))
    bool bRenderHairStrandsInCustomDepthStencil = false;

    UPROPERTY(
        EditAnywhere,
        BlueprintReadWrite,
        Category="SPEAR",
        meta=(ClampMin=0, ClampMax=255, EditCondition="bRenderHairStrandsInCustomDepthStencil && bCanEditCustomDepthSettings"))
    int32 HairStrandsCustomStencilValue = 0;

    // Only used for the EditConditions above, which can't depend on properties outside of this struct. Owners that know
    // whether custom depth is resolved set this to false if it isn't, e.g., ASpResolveToOpaqueRendererVisualizer sets
    // it based on ASpResolveToOpaqueRendererVisualizer::SceneTexture.
    UPROPERTY()
    bool bCanEditCustomDepthSettings = true;
};

// The buffers that SpResolveToOpaqueRenderer can resolve, or store copies of, see SpResolveToOpaqueRenderer::getOutputBuffers(...)
// and SpResolveToOpaqueRenderer::storePreHairStrandBuffer_RenderThread(...). CustomDepth refers to the custom depth
// texture, which stores both custom depth and custom stencil.
enum class SpResolveToOpaqueBufferId
{
    SceneColor  = 0,
    SceneDepth  = 1,
    GBufferA    = 2,
    GBufferB    = 3,
    GBufferC    = 4,
    GBufferD    = 5,
    Velocity    = 6,
    CustomDepth = 7
};

// Also used by SpLightingOnlyRenderer, and by SpProxyIdRenderer, which only uses pre_hair_strand_buffers_.
struct SpResolveToOpaqueRenderState
{
    // Set by SpResolveToOpaqueRenderer::updateSpResolveToOpaqueRenderState_RenderThread(...).
    FSpResolveToOpaqueRenderSettings render_settings_;

    // The buffers that SpResolveToOpaqueRenderer resolves, i.e., scene depth and the GBuffer textures that
    // the resolved scene textures are stored in, see SpResolveToOpaqueRenderer::getOutputBuffers(...).
    std::set<SpResolveToOpaqueBufferId> output_buffers_;

    //
    // Options for derived renderers (e.g., SpLightingOnlyRenderer), which set them directly after calling SpResolveToOpaqueRenderer::updateSpResolveToOpaqueRenderState_RenderThread(...).
    // These options aren't user-facing, so they aren't in FSpResolveToOpaqueRenderSettings, and they are left unchanged by
    // SpResolveToOpaqueRenderer::updateSpResolveToOpaqueRenderState_RenderThread(...).
    //

    // If this is set to true, each pixel that contains a resolved translucent surface stores scene_color_ in scene color,
    // e.g., so the pixel doesn't keep emissive or precomputed lighting from the surface behind it. Otherwise, scene
    // color isn't modified, see SpResolveToOpaqueRenderer::resolveTranslucentSurfacesToOpaque_RenderThread(...).
    bool overwrite_scene_color_ = false;
    FLinearColor scene_color_ = FLinearColor::Transparent;

    // If this is set to true, each pixel that contains a resolved translucent surface stores shading_model_ instead of
    // the surface's own shading model, see SpResolveToOpaqueRenderer::resolveTranslucentSurfacesToOpaque_RenderThread(...).
    // shading_model_ must not be MSM_ThinTranslucent, which the deferred lighting passes don't support.
    bool overwrite_shading_model_ = false;
    EMaterialShadingModel shading_model_ = MSM_DefaultLit;

    // If this is set to true, each pixel that contains an opaque, masked, or resolved translucent surface that uses the
    // hair shading model (e.g., a hair card or hair mesh) stores its vertex normal instead of the hair tangent in GBufferA,
    // so it can be lit like any other surface if its shading model is changed. Hair strands keep the hair tangent, see
    // SpResolveToOpaqueRenderer::overwriteGBufferHairNormalsWithVertexNormals_RenderThread(...).
    bool overwrite_hair_normals_with_vertex_normals_ = false;

    // If this is set to false, resolved translucent surfaces don't write their base color into GBufferC, e.g., because
    // a later pass overwrites it anyway, see SpResolveToOpaqueRenderer::resolveTranslucentSurfacesToOpaque_RenderThread(...).
    bool write_base_color_ = true;

    //
    // Used internally by SpResolveToOpaqueRenderer. Not set by SpResolveToOpaqueRenderer::updateSpResolveToOpaqueRenderState_RenderThread(...).
    //

    // Copies of buffers from before hair strands are composited into them for each view, see SpResolveToOpaqueRenderer::storePreHairStrandBuffer_RenderThread(...).
    // Each copy belongs to the FRDGBuilder that created it, so the copies for each view are removed when that FRDGBuilder
    // executes.
    std::map<const FSceneView*, std::map<SpResolveToOpaqueBufferId, FRDGTextureRef>> pre_hair_strand_buffers_;
};

// Equivalent to FHairStrandsTilePassVS in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsTile.h, which
// isn't exported from the Renderer module. This vertex shader expands each hair tile into a quad. Also used by SpProxyIdRenderer.
class FSpHairTilePassVS : public FGlobalShader
{
public:
    DECLARE_GLOBAL_SHADER(FSpHairTilePassVS);
    SHADER_USE_PARAMETER_STRUCT(FSpHairTilePassVS, FGlobalShader);

    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER(FIntPoint, ViewMin)
        SHADER_PARAMETER(int32, bRectPrimitive)
        SHADER_PARAMETER(uint32, TileType)
        SHADER_PARAMETER(FVector2f, ViewInvSize)
        SHADER_PARAMETER_RDG_BUFFER_SRV(Buffer, TileDataBuffer)
        RDG_BUFFER_ACCESS(TileIndirectBuffer, ERHIAccess::IndirectArgs)
    END_SHADER_PARAMETER_STRUCT()

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& parameters);
    static void ModifyCompilationEnvironment(const FGlobalShaderPermutationParameters& parameters, FShaderCompilerEnvironment& environment);
};

// Shader parameters for passes that draw mesh batches with AddSimpleMeshPass(...), see SpResolveToOpaqueRenderer::createMeshPassParameters_RenderThread(...).
// AddSimpleMeshPass(...) only fills in InstanceCullingDrawParams.Scene if we pass it an FInstanceCullingManager, which
// isn't available to us, so we bind the Scene uniform buffer ourselves, otherwise our shaders would read whatever was
// previously bound in its slot (see FShader_VirtualTextureMaterialDraw in Engine/Source/Runtime/Renderer/Private/VT/RuntimeVirtualTextureRender.cpp
// for the same pattern). Also used by SpLightingOnlyRenderer and SpProxyIdRenderer.
BEGIN_SHADER_PARAMETER_STRUCT(FSpMeshPassParameters, )
    SHADER_PARAMETER_STRUCT_INCLUDE(FViewShaderParameters, View)
    SHADER_PARAMETER_RDG_UNIFORM_BUFFER(FSceneUniformParameters, Scene)
    SHADER_PARAMETER_STRUCT_INCLUDE(FInstanceCullingDrawParams, InstanceCullingDrawParams)
    RENDER_TARGET_BINDING_SLOTS()
END_SHADER_PARAMETER_STRUCT()

class SpResolveToOpaqueRenderer
{
public:
    SpResolveToOpaqueRenderer() = delete;
    ~SpResolveToOpaqueRenderer() = delete;

    //
    // Resolve-to-opaque rendering. Unreal's renderer composites hair strands into scene depth and the GBuffer with
    // partial coverage, and it doesn't draw translucent surfaces into scene depth or the GBuffer at all. So post-process
    // materials that read scene depth or GBuffer-based scene textures see hair strands with arbitrarily low coverage,
    // and don't see translucent surfaces at all. SpResolveToOpaqueRenderer resolves both to opaque, so these scene
    // textures contain exactly one surface per pixel, which is what post-process materials that read metadata expect.
    // Scene color isn't modified unless SpResolveToOpaqueRenderState::overwrite_scene_color_ is set, so by default,
    // post-process materials that read scene color aren't affected. Velocity is resolved like the GBuffer, and also
    // contains the velocity due to camera motion wherever Unreal's renderer didn't write a velocity. Custom depth and
    // custom stencil can optionally contain hair strands and more translucent surfaces than Unreal's renderer draws into
    // them, see FSpResolveToOpaqueRenderSettings.
    //

    // Called on the game thread, because console variables can only be read on the game thread. Returns scene depth and
    // the buffers that scene_textures are stored in, i.e., GBuffer textures, the velocity texture, and the custom depth
    // texture. Asserts that every scene texture is supported, that the console variables that control these buffers
    // enable them, and that r.HairStrands.WriteGBufferData and r.VelocityOutputPass let us restore these buffers in
    // hair strand pixels if settings.HairCoverageThreshold is greater than 0.
    static std::set<SpResolveToOpaqueBufferId> getOutputBuffers(const std::set<ESceneTextureId>& scene_textures, const FSpResolveToOpaqueRenderSettings& sp_resolve_to_opaque_render_settings);

    static void updateSpResolveToOpaqueRenderState_RenderThread(
        FRHICommandListBase& rhi_command_list,
        SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state,
        const FSpResolveToOpaqueRenderSettings& sp_resolve_to_opaque_render_settings,
        const std::set<SpResolveToOpaqueBufferId>& sp_resolve_to_opaque_output_buffers);

    static void postRenderBasePassDeferred_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

    static void prePostProcessPass_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const FPostProcessingInputs& inputs,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

    // Returns true if vertex_factory_type is FHairCardsVertexFactory. Hair cards and hair meshes are both rendered with
    // FHairCardsVertexFactory (see FHairGroupInstance::FCards and FHairGroupInstance::FMeshes in Engine/Plugins/Runtime/HairStrands/Source/HairStrandsCore/Public/GroomInstance.h).
    // Public because it is also used by shader compilation helper functions and mesh processors.
    static bool isHairCardsVertexFactoryType(const FVertexFactoryType* vertex_factory_type);

protected:

    //
    // Helper functions for implementing derived renderers, i.e., SpLightingOnlyRenderer and SpProxyIdRenderer.
    //

    // Returns true if view contains hair strands. This is known after visibility has been computed, i.e., before the
    // base pass, so it can be used to avoid work that is only needed for hair strands.
    static bool hasHairStrands_RenderThread(const FSceneView& view);

    // Returns shader parameters for a pass in view that draws mesh batches with AddSimpleMeshPass(...), with View and
    // Scene filled in. The caller fills in RenderTargets. FViewInfo::GetShaderParameters() isn't exported from the
    // Renderer module, so we fill in FViewShaderParameters ourselves (see FViewInfo::GetShaderParameters() in Engine/Source/Runtime/Renderer/Private/SceneRendering.cpp).
    static FSpMeshPassParameters* createMeshPassParameters_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view);

    // Adds exactly the mesh batches that Unreal's renderer drew in its base pass (or would have drawn in its translucency
    // pass) for view to mesh_processor, i.e., the static mesh batches whose bits are set in StaticMeshVisibilityMap, which
    // accounts for LOD selection, and the dynamic mesh elements that are rendered in the main pass, e.g., for skeletal
    // meshes (see ComputeAndMarkRelevanceForViewParallel(...) in Engine/Source/Runtime/Renderer/Private/SceneVisibility.cpp,
    // and the shadow depth pass in Engine/Source/Runtime/Renderer/Private/ShadowSetup.cpp for the same pattern).
    // Disabling the Translucency show flag doesn't affect visibility, so translucent mesh batches are still added. We
    // skip the static mesh batches of each visible primitive for which should_add_primitive(primitive_index) returns
    // false, but we add every dynamic mesh element, so mesh_processor must ignore the mesh batches that it doesn't want.
    // Called from the lambda that is passed to AddSimpleMeshPass(...).
    static void addMainPassMeshBatches_RenderThread(const FSceneView& view, FMeshPassProcessor& mesh_processor, const std::function<bool(int32_t primitive_index)>& should_add_primitive);

    // Called after the base pass, before Unreal's renderer composites hair strands into scene color, scene depth, and
    // the GBuffer.
    //
    // Goal: store a copy of the buffer identified by sp_resolve_to_opaque_buffer_id, so it can be used after hair strands
    // have been composited into the buffer, see getPreHairStrandBuffer_RenderThread(...).
    //
    // Preconditions: sp_resolve_to_opaque_render_state.pre_hair_strand_buffers_ doesn't contain a copy of the buffer
    // identified by sp_resolve_to_opaque_buffer_id for view.
    //
    // Postconditions: sp_resolve_to_opaque_render_state.pre_hair_strand_buffers_ contains a copy of the buffer
    // identified by sp_resolve_to_opaque_buffer_id for view. The copy belongs to graph_builder, so the copies for view
    // are removed when graph_builder executes. The buffer is unchanged.

    static void storePreHairStrandBuffer_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state,
        SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id);

    // Returns the copy of the buffer identified by sp_resolve_to_opaque_buffer_id that storePreHairStrandBuffer_RenderThread(...)
    // stored for view. Must be called in the same FRDGBuilder as storePreHairStrandBuffer_RenderThread(...).
    static FRDGTextureRef getPreHairStrandBuffer_RenderThread(
        const FSceneView& view,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state,
        SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id);

    // Called after the base pass (by SpLightingOnlyRenderer) or after resolveHairStrandsToOpaque_RenderThread(...), and
    // before resolveTranslucentSurfacesToOpaque_RenderThread(...).
    //
    // Goal: if sp_resolve_to_opaque_render_state.overwrite_hair_normals_with_vertex_normals_ is set, let
    // hair cards and hair meshes be lit like any other surface if their shading model is changed. Pixels that use the
    // hair shading model store the hair tangent instead of the normal, so we replace it with the surface's vertex
    // normal, i.e., the normal of the hair card or hair mesh itself.
    //
    // Preconditions: scene depth and the GBuffer contain the opaque and masked surfaces that Unreal's base pass drew.
    // Substrate is disabled, i.e., the GBuffer uses the legacy layout.
    //
    // Postconditions: if overwrite_hair_normals_with_vertex_normals_ is set and sp_resolve_to_opaque_render_state.output_buffers_
    // contains GBufferA, then wherever an opaque or masked surface that uses the hair shading model is visible in the
    // GBuffer, GBufferA.rgb contains its vertex normal (flipped for back faces of two-sided materials), and GBufferB
    // still contains the hair shading model. Every other pixel is unchanged. Nanite meshes aren't drawn, so their hair
    // pixels keep the hair tangent. Hair surfaces are moved towards the camera by the depth biases before they are
    // depth-tested against the base pass depth, see FSpResolveToOpaqueRenderSettingsBase::DepthBias and FSpResolveToOpaqueRenderSettingsBase::SlopeScaledDepthBias.
    // See SpCore/Shaders/SpOverwriteGBufferHairNormalsWithVertexNormals.usf.

    static void overwriteGBufferHairNormalsWithVertexNormals_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

    // Called after overwriteGBufferHairNormalsWithVertexNormals_RenderThread(...).
    //
    // Goal: draw translucent surfaces into scene depth and the GBuffer as if they were opaque, i.e., with the same
    // GBuffer data that the base pass would write for an opaque surface with the same material, except where
    // sp_resolve_to_opaque_render_state says otherwise (e.g., overwrite_shading_model_), and except that we also store
    // the normal of surfaces that use the unlit shading model, which the base pass doesn't store.
    //
    // Preconditions: scene depth and the GBuffer contain the opaque and masked surfaces that Unreal's renderer drew,
    // and if called before post-processing, the hair strands that Unreal's renderer drew, resolved to opaque by
    // resolveHairStrandsToOpaque_RenderThread(...). Substrate is disabled, i.e., the GBuffer uses the legacy layout.
    //
    // Postconditions: wherever a translucent surface passes the depth test and its opacity is greater than sp_resolve_to_opaque_render_state.render_settings_.HairOpacityThreshold
    // for hair cards and hair meshes, or TranslucentOpacityThreshold for every other surface, scene depth contains its
    // depth, the GBuffer textures in sp_resolve_to_opaque_render_state.output_buffers_ contain its GBuffer data (except
    // for its base color if write_base_color_ is false), the velocity texture contains its velocity if output_buffers_
    // contains it, and if overwrite_scene_color_ is set, scene color contains scene_color_. Overlapping translucent surfaces are resolved in depth order. Every other pixel, and every other
    // buffer, is unchanged. See SpCore/Shaders/SpResolveTranslucentSurfacesToOpaque.usf.

    static void resolveTranslucentSurfacesToOpaque_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

private:

    // Called after the base pass, before Unreal's renderer composites hair strands into scene depth and the GBuffer.
    //
    // Goal: let resolveHairStrandsToOpaque_RenderThread(...) give hair strand pixels whose coverage is less than sp_resolve_to_opaque_render_state.render_settings_.HairCoverageThreshold
    // the scene depth and GBuffer data of whatever is behind the hair. By the time it is called, Unreal's renderer has
    // already composited hair strands into scene depth and the GBuffer, so we store copies from before that happens.
    // GBuffer decals are drawn in the base pass if DBuffer decals are enabled, so they are in our copies.
    //
    // Preconditions: scene depth and the GBuffer contain the opaque and masked surfaces that Unreal's base pass drew.
    // Substrate is disabled, i.e., the GBuffer uses the legacy layout.
    //
    // Postconditions: if the coverage threshold is greater than 0 and view contains hair strands, sp_resolve_to_opaque_render_state.pre_hair_strand_buffers_
    // contains copies of the buffers in sp_resolve_to_opaque_render_state.output_buffers_ for view, except for the
    // custom depth texture, see isPreHairStrandBuffer(...) and storePreHairStrandBuffer_RenderThread(...).
    // Scene depth and the GBuffer are unchanged.

    static void storePreHairStrandBuffers_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

    // Called before post-processing, in the same FRDGBuilder as storePreHairStrandBuffers_RenderThread(...), and
    // before resolveTranslucentSurfacesToOpaque_RenderThread(...), because Unreal's renderer draws translucent surfaces
    // after hair strands.
    //
    // Goal: resolve hair strands to opaque, i.e., remove hair strands from scene depth and the GBuffer wherever their
    // coverage is too low.
    //
    // Preconditions: scene depth and the GBuffer contain everything that Unreal's renderer drew before post-processing,
    // including hair strands. If sp_resolve_to_opaque_render_state.render_settings_.HairCoverageThreshold is greater
    // than 0 and view contains hair strands, storePreHairStrandBuffers_RenderThread(...) has stored copies of the
    // buffers in sp_resolve_to_opaque_render_state.output_buffers_.
    //
    // Postconditions: each hair strand pixel whose coverage is less than the coverage threshold contains the value from
    // the stored copies in the buffers in sp_resolve_to_opaque_render_state.output_buffers_, i.e., whatever is behind
    // the hair. Every other pixel is unchanged. See SpCore/Shaders/SpResolveHairStrandsToOpaque.usf.

    static void resolveHairStrandsToOpaque_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

    // Called by resolveHairStrandsToOpaque_RenderThread(...) once for each buffer in sp_resolve_to_opaque_render_state.output_buffers_.
    //
    // Goal: overwrite the scene texture identified by sp_resolve_to_opaque_buffer_id with its stored copy wherever hair
    // strand coverage is greater than 0 and less than sp_resolve_to_opaque_render_state.render_settings_.HairCoverageThreshold.
    // We only draw hair tiles, because hair coverage is only cleared inside hair tiles, so outside hair tiles it can
    // contain stale data from previously rendered views.
    //
    // Preconditions: sp_resolve_to_opaque_render_state.pre_hair_strand_buffers_ contains a copy of the scene texture
    // identified by sp_resolve_to_opaque_buffer_id for view, from before hair strands were composited into it.
    //
    // Postconditions: see resolveHairStrandsToOpaque_RenderThread(...).

    static void restorePreHairStrandBuffer_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state,
        SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id);

    // Called after the base pass, before Unreal's renderer creates the scene texture uniform buffer that post-process
    // materials read from.
    //
    // Goal: let post-process materials read the velocity texture and the custom depth texture after we draw into them.
    // Unreal's renderer only binds these textures to the scene texture uniform buffer if they have been produced by
    // the time the uniform buffer is created, which is before prePostProcessPass_RenderThread(...) is called, and it
    // doesn't produce them if it has nothing to draw into them, e.g., if nothing is moving or no primitives render
    // custom depth (see CreateSceneTextureUniformBuffer(...) in Engine/Source/Runtime/Renderer/Private/SceneTextures.cpp).
    //
    // Preconditions: none.
    //
    // Postconditions: if sp_resolve_to_opaque_render_state.output_buffers_ contains the velocity texture or the custom
    // depth texture, and Unreal's renderer hasn't produced it yet, it is cleared to its clear value, which is also the
    // value that Unreal's renderer would clear it to. If the custom depth texture is cleared, the custom stencil SRV is
    // created, like Unreal's renderer creates it after drawing into custom depth. Every other buffer is unchanged.

    static void clearUnproducedOutputBuffers_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

    // Called before post-processing, after resolveHairStrandsToOpaque_RenderThread(...).
    //
    // Goal: if sp_resolve_to_opaque_render_state.render_settings_.bRenderHairStrandsInCustomDepthStencil is set, draw
    // the hair strands that resolveHairStrandsToOpaque_RenderThread(...) keeps into custom depth and custom stencil,
    // because Unreal's renderer never draws hair strands into them.
    //
    // Preconditions: if sp_resolve_to_opaque_render_state.output_buffers_ contains the custom depth texture, it has
    // been produced, see clearUnproducedOutputBuffers_RenderThread(...).
    //
    // Postconditions: if bRenderHairStrandsInCustomDepthStencil is set and sp_resolve_to_opaque_render_state.output_buffers_
    // contains the custom depth texture, then in each hair strand pixel whose coverage is greater than 0 and at or above
    // sp_resolve_to_opaque_render_state.render_settings_.HairCoverageThreshold, and whose closest hair strand passes the
    // depth test against custom depth, custom depth contains the depth of the closest hair strand, and if r.CustomDepth
    // is 3, custom stencil contains HairStrandsCustomStencilValue. Hair strands are only drawn where they are visible in
    // scene depth, unlike primitives that render custom depth, which are drawn even where they are occluded. Every
    // other pixel, and every other buffer, is unchanged. See MainCustomDepthPS(...) in SpCore/Shaders/SpResolveHairStrandsToOpaque.usf.

    static void drawHairStrandsIntoCustomDepth_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

    // Called before post-processing.
    //
    // Goal: draw translucent surfaces into custom depth and custom stencil as if they were opaque, like resolveTranslucentSurfacesToOpaque_RenderThread(...)
    // draws them into scene depth and the GBuffer.
    //
    // Preconditions: if sp_resolve_to_opaque_render_state.output_buffers_ contains the custom depth texture, it has
    // been produced, see clearUnproducedOutputBuffers_RenderThread(...).
    //
    // Postconditions: if sp_resolve_to_opaque_render_state.output_buffers_ contains the custom depth texture, then
    // wherever a translucent surface whose primitive renders custom depth, and whose material allows custom depth writes
    // (or sp_resolve_to_opaque_render_state.render_settings_.bForceAllowCustomDepthWrites is set), passes the depth
    // test against custom depth, and its opacity is greater than HairOpacityThreshold for hair cards and hair meshes,
    // or TranslucentOpacityThreshold for every other surface, custom depth contains its depth, and if r.CustomDepth is
    // 3, custom stencil contains its custom stencil value, written with its custom stencil write mask, like Unreal's
    // renderer writes it. Every other pixel, and every other buffer, is unchanged. Pixels that Unreal's renderer drew
    // into custom depth are kept even if their opacity is less than our threshold. See MainCustomDepthPS(...) in
    // SpCore/Shaders/SpResolveTranslucentSurfacesToOpaque.usf.

    static void drawTranslucentSurfacesIntoCustomDepth_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

    // Called before post-processing, after every other pass that writes velocity.
    //
    // Goal: write the velocity due to camera motion into every pixel that doesn't contain a velocity, e.g., because it
    // contains a static primitive. Post-process materials compute the velocity due to camera motion for these pixels
    // incorrectly when the camera is moving, because PostProcessVelocityLookup(...) in Engine/Shaders/Private/MaterialTemplate.ush
    // uses the pixel's UV coordinates as its screen position. Temporal super resolution treats pixels that contain a
    // velocity as moving (see FetchAndComputeScreenVelocity(...) in Engine/Shaders/Private/TemporalSuperResolution/TSRDepthVelocityAnalysis.ush),
    // so this changes how it blends the final image.
    //
    // Preconditions: if sp_resolve_to_opaque_render_state.output_buffers_ contains the velocity texture, it has been
    // produced, see clearUnproducedOutputBuffers_RenderThread(...), and scene depth has been resolved.
    //
    // Postconditions: if sp_resolve_to_opaque_render_state.output_buffers_ contains the velocity texture, each pixel
    // of view that didn't contain a velocity contains the velocity due to camera motion at its resolved scene depth.
    // Every other pixel, and every other buffer, is unchanged. See SpCore/Shaders/SpWriteMissingVelocityWithCameraMotion.usf.

    static void writeMissingVelocityWithCameraMotion_RenderThread(
        FRDGBuilder& graph_builder,
        const FSceneView& view,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);

    // Returns true if a copy of the buffer identified by sp_resolve_to_opaque_buffer_id is stored before hair strands
    // are composited into it, and restored afterwards. Unreal's renderer never draws hair strands into custom depth, so
    // we don't need a copy of it, see drawHairStrandsIntoCustomDepth_RenderThread(...).
    static bool isPreHairStrandBuffer(SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id);

    // Returns the scene texture identified by sp_resolve_to_opaque_buffer_id for view.
    static FRDGTextureRef getSceneTexture_RenderThread(const FSceneView& view, SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id);

    // Returns a blend state that only writes the GBuffer textures in sp_resolve_to_opaque_render_state.output_buffers_,
    // and doesn't write base color (GBufferC.rgb) if sp_resolve_to_opaque_render_state.write_base_color_ is false,
    // assuming that GBufferA, GBufferB, GBufferC, and GBufferD are bound to render targets 0, 1, 2, and 3, followed by
    // scene color and the velocity texture (if bound), which are always written, see resolveTranslucentSurfacesToOpaque_RenderThread(...).
    static FRHIBlendState* getBlendState(const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state);
};

//
// ASpResolveToOpaqueRendererVisualizer renders the viewport with SpResolveToOpaqueRenderer, see ASpRendererVisualizer.
// SpResolveToOpaqueRenderer only modifies scene depth and the GBuffer after lighting, so its effect isn't visible in the
// lit image. So we display SceneTexture in the viewport with the corresponding PPM_*_Visualizer material, see
// editor/create_asset_m_ppm_visualizer_materials.py. We disable anti-aliasing, so the scene texture isn't blended across
// pixels or frames. ASpRendererVisualizer::bEnableSpRendering can be set to false to display the scene texture that
// Unreal's renderer wrote instead, for comparison.
//

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpResolveToOpaqueRendererVisualizer : public ASpRendererVisualizer
{
    GENERATED_BODY()

public:
    ASpResolveToOpaqueRendererVisualizer();
    ~ASpResolveToOpaqueRendererVisualizer() override;

    // UObject interface
    void BeginDestroy() override;
    #if WITH_EDITOR // defined in an auto-generated header
        void PostEditChangeProperty(FPropertyChangedEvent& property_changed_event) override;
    #endif

    // AActor interface
    void BeginPlay() override;
    void EndPlay(const EEndPlayReason::Type end_play_reason) override;
    void Destroyed() override;

    // The scene texture to resolve and display. Scene depth is always resolved, so translucent surfaces are resolved in
    // depth order. Only scene depth, scene textures that are stored in GBufferA, GBufferB, GBufferC, and GBufferD,
    // velocity, custom depth, and custom stencil are supported, see SpResolveToOpaqueRenderer::getOutputBuffers(...).
    UPROPERTY(
        EditAnywhere,
        BlueprintReadWrite,
        Category="SPEAR",
        meta=(ValidEnumValues="PPI_SceneDepth, PPI_DiffuseColor, PPI_SpecularColor, PPI_SubsurfaceColor, PPI_BaseColor, PPI_Specular, PPI_Metallic, PPI_WorldNormal, PPI_Opacity, PPI_Roughness, PPI_MaterialAO, PPI_ShadingModelColor, PPI_ShadingModelID, PPI_StoredBaseColor, PPI_StoredSpecular, PPI_Velocity, PPI_CustomDepth, PPI_CustomStencil"))
    TEnumAsByte<ESceneTextureId> SceneTexture = PPI_SceneDepth;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    FSpResolveToOpaqueRenderSettings ResolveToOpaqueRenderSettings;

    // The InputMin and InputMax parameters of VisualizerMaterial, see editor/create_asset_m_ppm_visualizer_materials.py.
    // These are reset to VisualizerMaterial's default values whenever SceneTexture changes, and they are hidden if
    // VisualizerMaterial doesn't have these parameters (e.g., PPM_ShadingModelID_Visualizer).
    UPROPERTY(Transient, EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(EditCondition="bVisualizerMaterialHasInputRange", EditConditionHides))
    float VisualizerInputMin = 0.0f;

    UPROPERTY(Transient, EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(EditCondition="bVisualizerMaterialHasInputRange", EditConditionHides))
    float VisualizerInputMax = 1.0f;

    // The MaxFlowMagnitude parameter of VisualizerMaterial, i.e., the optical flow magnitude in pixels that is displayed
    // with full saturation, see editor/create_asset_m_ppm_visualizer_materials.py. This is reset to VisualizerMaterial's
    // default value whenever SceneTexture changes, and it is hidden if VisualizerMaterial doesn't have this parameter.
    UPROPERTY(Transient, EditAnywhere, BlueprintReadWrite, Category="SPEAR", meta=(EditCondition="bVisualizerMaterialHasMaxFlowMagnitude", EditConditionHides))
    float VisualizerMaxFlowMagnitude = 1.0f;

    // The PPM_*_Visualizer material instance that displays SceneTexture, see setupViewImpl(...).
    UPROPERTY(Transient, VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    TObjectPtr<UMaterialInstanceDynamic> VisualizerMaterial = nullptr;

protected:

    // ASpRendererVisualizer interface
    void initializeImpl() override;
    void terminateImpl() override;
    void updateRenderState() override;
    void resetRenderState_RenderThread() override;
    void setupViewImpl(FSceneViewFamily& view_family, FSceneView& view) override;
    void postRenderBasePassDeferredImpl_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets) override;
    void prePostProcessPassImpl_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs) override;

private:
    // Sets ResolveToOpaqueRenderSettings.bCanEditCustomDepthSettings based on SceneTexture.
    void updateCanEditCustomDepthSettings();

    // Only used for the EditCondition on VisualizerInputMin and VisualizerInputMax.
    UPROPERTY(Transient)
    bool bVisualizerMaterialHasInputRange = false;

    // Only used for the EditCondition on VisualizerMaxFlowMagnitude.
    UPROPERTY(Transient)
    bool bVisualizerMaterialHasMaxFlowMagnitude = false;

    // The SceneTexture that VisualizerMaterial displays. Only accessed on the game thread.
    ESceneTextureId scene_texture_ = PPI_SceneDepth;

    // Console variable that initializeImpl() sets. Only accessed on the game thread.
    ScopedConsoleVariable scoped_console_variable_;

    // Only accessed on the render thread.
    SpResolveToOpaqueRenderState sp_resolve_to_opaque_render_state_rt_;
};
