//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpProxyIdRenderer.h"

#include <stdint.h> // int32_t, uint32_t

#include <map>
#include <utility> // std::move
#include <vector>

#include <CommonRenderResources.h>               // GFilterVertexDeclaration
#include <Components/InstancedStaticMeshComponent.h>
#include <Components/PrimitiveComponent.h>
#include <Components/SceneCaptureComponent2D.h>
#include <Components/SkeletalMeshComponent.h>
#include <Components/StaticMeshComponent.h>
#include <Containers/Array.h>
#include <Containers/DynamicRHIResourceArray.h>  // TResourceArray
#include <Engine/SkeletalMesh.h>
#include <Engine/SkinnedAssetCommon.h>           // FSkeletalMeshLODInfo
#include <Engine/StaticMesh.h>
#include <Engine/TextureRenderTarget2D.h>
#include <GameFramework/Actor.h>
#include <GameFramework/WorldSettings.h>
#include <GlobalShader.h>                        // FGlobalShaderPermutationParameters, IMPLEMENT_GLOBAL_SHADER
#include <HAL/Platform.h>                        // int32
#include <HairStrandsInterface.h>                // EHairStrandsShaderType, IsHairStrandsSupported
#include <LegacyScreenPercentageDriver.h>
#include <MaterialShared.h>                      // FMaterial, FMaterialShaders, FMaterialShaderTypes, IsTranslucentBlendMode
#include <Materials/MaterialRenderProxy.h>       // FMaterialRenderProxy
#include <Misc/CoreMiscDefines.h>                // INDEX_NONE
#include <Math/IntPoint.h>                       // FIntPoint
#include <Math/IntRect.h>                        // FIntRect
#include <Math/UnrealMathUtility.h>              // FMath
#include <Math/Vector2D.h>                       // FVector2f
#include <MeshBatch.h>                           // FMeshBatch, FMeshBatchAndRelevance
#include <MeshMaterialShader.h>                  // FMeshMaterialShader, FMeshMaterialShaderElementData, FMeshMaterialShaderPermutationParameters
#include <MeshPassProcessor.h>                   // FMeshPassProcessor, FMeshPassProcessorRenderState, TMeshProcessorShaders
#include <MeshPassProcessor.inl>                 // FMeshPassProcessor::BuildMeshDrawCommands
#include <PipelineStateCache.h>                  // SetGraphicsPipelineState
#include <PrimitiveSceneInfo.h>                  // FPrimitiveSceneInfo
#include <PrimitiveSceneProxy.h>                 // FPrimitiveSceneProxy
#include <PostProcess/PostProcessInputs.h>       // FPostProcessingInputs
#include <RenderGraphBuilder.h>                  // FRDGBuilder
#include <RenderGraphDefinitions.h>              // ERDGPassFlags
#include <RenderGraphEvent.h>                    // RDG_EVENT_NAME
#include <RenderGraphUtils.h>                    // AddCopyTexturePass, CreateStructuredBuffer
#include <Rendering/SkeletalMeshLODRenderData.h> // FSkelMeshRenderSection
#include <Rendering/SkeletalMeshRenderData.h>    // FSkeletalMeshRenderData
#include <RHICommandList.h>                      // ERHIAccess, FRHICommandList, FRHICommandListImmediate, FRHITransitionInfo
#include <RHIDefinitions.h>                      // CF_Always, ERenderTargetLoadAction, ERHIZBuffer, PT_RectList, PT_TriangleList
#include <RHIResources.h>                        // FGraphicsPipelineStateInitializer
#include <RHIStaticStates.h>                     // TStaticBlendState, TStaticDepthStencilState, TStaticRasterizerState
#include <SceneInterface.h>
#include <SceneRendererInterface.h>              // GetSceneUniformBufferRef
#include <SceneUniformBuffer.h>                  // FSceneUniformParameters
#include <SceneTexturesConfig.h>                 // FSceneTextureUniformParameters
#include <SceneView.h>                           // FSceneView, FSceneViewFamily, FSceneViewFamilyContext, FSceneViewInitOptions, FViewUniformShaderParameters
#include <ShaderCore.h>                          // FShaderCompilerEnvironment
#include <ShaderParameterMacros.h>               // BEGIN_SHADER_PARAMETER_STRUCT, FRenderTargetBinding, FRenderTargetBindingSlots, RDG_BUFFER_ACCESS, RENDER_TARGET_BINDING_SLOTS
#include <ShaderParameterStruct.h>               // SetShaderParameters, SHADER_USE_PARAMETER_STRUCT
#include <ShaderPermutation.h>                   // SHADER_PERMUTATION_BOOL, TShaderPermutationDomain
#include <SimpleMeshDrawCommandPass.h>           // AddSimpleMeshPass, FDynamicPassMeshDrawListContext, FInstanceCullingDrawParams
#include <SkeletalMeshSceneProxy.h>              // FSkeletalMeshSceneProxy
#include <SkeletalRenderPublic.h>                // FSkeletalMeshObject
#include <StaticMeshBatch.h>                     // FStaticMeshBatch
#include <StaticMeshResources.h>                 // FStaticMeshLODResources, FStaticMeshRenderData
#include <Templates/Casts.h>

// private headers need custom include paths in SpModuleRules.Build.cs
#include <HairStrands/HairStrandsData.h> // FHairStrandsTiles, FHairStrandsViewData, FHairStrandsVisibilityData
#include <ScenePrivate.h>                // FScene
#include <ScenePrivateBase.h>            // FSceneSetBitIterator
#include <SceneRendering.h>              // FViewInfo

#include "SpCore/Assert.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"

//
// Shader compilation helper functions
//

// Hair cards and hair meshes are both rendered with FHairCardsVertexFactory (see FHairGroupInstance::FCards and FHairGroupInstance::FMeshes
// in Engine/Plugins/Runtime/HairStrands/Source/HairStrandsCore/Public/GroomInstance.h), so we only need to compile our
// hair shaders for that vertex factory.
static bool isHairCardsVertexFactory(const FMeshMaterialShaderPermutationParameters& parameters)
{
    return Unreal::toStdString(parameters.VertexFactoryType->GetFName()) == "FHairCardsVertexFactory";
}

static bool shouldCompileOverwriteSceneColorWithHairCardAndMeshProxyIdsShader(const FMeshMaterialShaderPermutationParameters& parameters)
{
    return IsHairStrandsSupported(EHairStrandsShaderType::Cards, parameters.Platform) && isHairCardsVertexFactory(parameters);
}

// Show-only meshes are non-Nanite mesh components, which don't get proxy components, see ProxyMeshComponentManager::createProxyComponents(...).
// For opaque and masked materials, we compile our shaders for the same materials as FHitProxyVS (see Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp),
// i.e., for the default material, and for materials that discard pixels, move vertices, or are two-sided. Every other
// opaque material covers exactly the same pixels as the default material, so it falls back to the default material, see
// FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor::addMeshBatch(...). Translucent materials can't fall back to the
// default material, because their pixels depend on their opacity, so we compile our shaders for every translucent
// surface material, like SpLightingOnlyRenderer does for its translucent GBuffer pass (see shouldCompileDrawTranslucentSurfacesIntoGBufferShader(...)
// in SpCore/SpLightingOnlyRenderer.cpp). Like FHitProxyVS, we don't support Nanite.
static bool shouldCompileOverwriteSceneColorWithShowOnlyMeshProxyIdsShader(const FMeshMaterialShaderPermutationParameters& parameters)
{
    bool opaque_or_masked =
        IsOpaqueOrMaskedBlendMode(parameters.MaterialParameters) &&
        (!parameters.MaterialParameters.bWritesEveryPixel ||
         parameters.MaterialParameters.bIsSpecialEngineMaterial ||
         parameters.MaterialParameters.bMaterialMayModifyMeshPosition ||
         parameters.MaterialParameters.bIsTwoSided);

    bool translucent =
        parameters.MaterialParameters.MaterialDomain == MD_Surface &&
        IsTranslucentBlendMode(parameters.MaterialParameters);

    return
        !parameters.VertexFactoryType->SupportsNaniteRendering() &&
        !isHairCardsVertexFactory(parameters) &&
        (opaque_or_masked || translucent);
}

//
// SPEAR proxy ID rendering for hair strands
//

// Proxy IDs are 24-bit, so this value can't be a proxy ID. Must match SpCore/Shaders/SpOverwriteSceneColorWithHairStrandProxyIds.usf.
static constexpr uint32_t s_skipped_hair_group_id = 0xffffffff;

// Equivalent to FHairStrandsTilePassVS in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsTile.h, which
// isn't exported from the Renderer module. This vertex shader expands each hair tile into a quad.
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

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& parameters)
    {
        return IsHairStrandsSupported(EHairStrandsShaderType::Strands, parameters.Platform);
    }

    static void ModifyCompilationEnvironment(const FGlobalShaderPermutationParameters& parameters, FShaderCompilerEnvironment& environment)
    {
        FGlobalShader::ModifyCompilationEnvironment(parameters, environment);
        environment.SetDefine(Unreal::toTCharPtr("SHADER_TILE_VS"), 1);
    }
};
IMPLEMENT_GLOBAL_SHADER(FSpHairTilePassVS, "/Engine/Private/HairStrands/HairStrandsVisibilityTile.usf", "MainVS", SF_Vertex);

// Adapted from FHairStrandsEmitHitProxyIdPS in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsVisibility.cpp.
class FSpOverwriteSceneColorWithHairStrandProxyIdsPS : public FGlobalShader
{
public:
    DECLARE_GLOBAL_SHADER(FSpOverwriteSceneColorWithHairStrandProxyIdsPS);
    SHADER_USE_PARAMETER_STRUCT(FSpOverwriteSceneColorWithHairStrandProxyIdsPS, FGlobalShader);

    class FUseCoverageThreshold : SHADER_PERMUTATION_BOOL("SP_HAIR_PROXY_IDS_USE_COVERAGE_THRESHOLD");
    using FPermutationDomain = TShaderPermutationDomain<FUseCoverageThreshold>;

    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_INCLUDE(FSpHairTilePassVS::FParameters, TileData)
        SHADER_PARAMETER_STRUCT_REF(FViewUniformShaderParameters, View)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<uint>, NodeIndex)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<FPackedHairVis>, NodeVisData)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<uint>, SpProxyIds)
        SHADER_PARAMETER(float, SpCoverageThreshold)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float>, CoverageTexture)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float4>, SpPreHairStrandsSceneColor)
        RENDER_TARGET_BINDING_SLOTS()
    END_SHADER_PARAMETER_STRUCT()

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& parameters)
    {
        return IsHairStrandsSupported(EHairStrandsShaderType::Strands, parameters.Platform);
    }
};
IMPLEMENT_GLOBAL_SHADER(FSpOverwriteSceneColorWithHairStrandProxyIdsPS, "/Plugin/SpCore/SpOverwriteSceneColorWithHairStrandProxyIds.usf", "MainPS", SF_Pixel);

//
// SPEAR proxy ID rendering with each mesh's own material
//

// Adapted from FHitProxyShaderElementData in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp. Hair
// cards use proxy_id_, and show-only meshes use proxy_ids_srv_, proxy_ids_offset_, and num_proxy_ids_, see SpCore/Shaders/SpOverwriteSceneColorWithMeshProxyIds.usf.
class FSpOverwriteSceneColorWithMeshProxyIdsShaderElementData : public FMeshMaterialShaderElementData
{
public:
    uint32_t proxy_id_                     = 0;
    FRHIShaderResourceView* proxy_ids_srv_ = nullptr;
    uint32_t proxy_ids_offset_             = 0;
    uint32_t num_proxy_ids_                = 0;
    float opacity_threshold_               = 0.0f;
    float depth_bias_                      = 0.0f;
    float slope_scaled_depth_bias_         = 0.0f;
};

// Adapted from FHitProxyVS in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp.
class FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS, MeshMaterial);
public:
    FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS() = default;
    FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer)
    {
        // SPF_Optional because shader pipelines can remove vertex shader outputs that the pixel shader doesn't read,
        // see FSpOverwriteSceneColorWithMeshProxyIdsPS::FSpOverwriteSceneColorWithMeshProxyIdsPS(...).
        SpProxyId.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpProxyId"), SPF_Optional);
    }

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileOverwriteSceneColorWithHairCardAndMeshProxyIdsShader(parameters);
    }

    static void ModifyCompilationEnvironment(const FMaterialShaderPermutationParameters& parameters, FShaderCompilerEnvironment& environment)
    {
        FMeshMaterialShader::ModifyCompilationEnvironment(parameters, environment);
        environment.SetDefine(Unreal::toTCharPtr("SP_USE_PROXY_ID_BUFFER"), 0);
    }

    void GetShaderBindings(
        const FScene* scene,
        ERHIFeatureLevel::Type feature_level,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        const FSpOverwriteSceneColorWithMeshProxyIdsShaderElementData& shader_element_data,
        FMeshDrawSingleShaderBindings& shader_bindings) const
    {
        FMeshMaterialShader::GetShaderBindings(scene, feature_level, primitive_scene_proxy, material_render_proxy, material, shader_element_data, shader_bindings);
        shader_bindings.Add(SpProxyId, shader_element_data.proxy_id_);
    }

    LAYOUT_FIELD(FShaderParameter, SpProxyId);
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS, TEXT("/Plugin/SpCore/SpOverwriteSceneColorWithMeshProxyIds.usf"), TEXT("MainVS"), SF_Vertex);

// Adapted from FHitProxyVS in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp.
class FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsVS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsVS, MeshMaterial);
public:
    FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsVS() = default;
    FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsVS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer)
    {
        // SPF_Optional for the same reason as FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS::FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS(...).
        SpProxyIds.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpProxyIds"), SPF_Optional);
        SpProxyIdsOffset.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpProxyIdsOffset"), SPF_Optional);
        SpNumProxyIds.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpNumProxyIds"), SPF_Optional);
    }

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileOverwriteSceneColorWithShowOnlyMeshProxyIdsShader(parameters);
    }

    static void ModifyCompilationEnvironment(const FMaterialShaderPermutationParameters& parameters, FShaderCompilerEnvironment& environment)
    {
        FMeshMaterialShader::ModifyCompilationEnvironment(parameters, environment);
        environment.SetDefine(Unreal::toTCharPtr("SP_USE_PROXY_ID_BUFFER"), 1);
    }

    void GetShaderBindings(
        const FScene* scene,
        ERHIFeatureLevel::Type feature_level,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        const FSpOverwriteSceneColorWithMeshProxyIdsShaderElementData& shader_element_data,
        FMeshDrawSingleShaderBindings& shader_bindings) const
    {
        SP_ASSERT(shader_element_data.proxy_ids_srv_);
        FMeshMaterialShader::GetShaderBindings(scene, feature_level, primitive_scene_proxy, material_render_proxy, material, shader_element_data, shader_bindings);
        shader_bindings.Add(SpProxyIds, shader_element_data.proxy_ids_srv_);
        shader_bindings.Add(SpProxyIdsOffset, shader_element_data.proxy_ids_offset_);
        shader_bindings.Add(SpNumProxyIds, shader_element_data.num_proxy_ids_);
    }

    LAYOUT_FIELD(FShaderResourceParameter, SpProxyIds);
    LAYOUT_FIELD(FShaderParameter, SpProxyIdsOffset);
    LAYOUT_FIELD(FShaderParameter, SpNumProxyIds);
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsVS, TEXT("/Plugin/SpCore/SpOverwriteSceneColorWithMeshProxyIds.usf"), TEXT("MainVS"), SF_Vertex);

// Adapted from FHitProxyPS in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp. Shared by hair cards
// and show-only meshes, because the proxy ID comes from the vertex shader.
class FSpOverwriteSceneColorWithMeshProxyIdsPS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpOverwriteSceneColorWithMeshProxyIdsPS, MeshMaterial);
public:
    FSpOverwriteSceneColorWithMeshProxyIdsPS() = default;
    FSpOverwriteSceneColorWithMeshProxyIdsPS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer)
    {
        // SPF_Optional because the shader compiler can remove our parameters from materials that discard every pixel
        // (see FHitProxyPS::FHitProxyPS(...)), and it removes SpOpacityThreshold from materials that aren't translucent.
        SpOpacityThreshold.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpOpacityThreshold"), SPF_Optional);
        SpDepthBias.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpDepthBias"), SPF_Optional);
        SpSlopeScaledDepthBias.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpSlopeScaledDepthBias"), SPF_Optional);
    }

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileOverwriteSceneColorWithHairCardAndMeshProxyIdsShader(parameters) || shouldCompileOverwriteSceneColorWithShowOnlyMeshProxyIdsShader(parameters);
    }

    void GetShaderBindings(
        const FScene* scene,
        ERHIFeatureLevel::Type feature_level,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        const FSpOverwriteSceneColorWithMeshProxyIdsShaderElementData& shader_element_data,
        FMeshDrawSingleShaderBindings& shader_bindings) const
    {
        FMeshMaterialShader::GetShaderBindings(scene, feature_level, primitive_scene_proxy, material_render_proxy, material, shader_element_data, shader_bindings);
        shader_bindings.Add(SpOpacityThreshold, shader_element_data.opacity_threshold_);
        shader_bindings.Add(SpDepthBias, shader_element_data.depth_bias_);
        shader_bindings.Add(SpSlopeScaledDepthBias, shader_element_data.slope_scaled_depth_bias_);
    }

    LAYOUT_FIELD(FShaderParameter, SpOpacityThreshold);
    LAYOUT_FIELD(FShaderParameter, SpDepthBias);
    LAYOUT_FIELD(FShaderParameter, SpSlopeScaledDepthBias);
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpOverwriteSceneColorWithMeshProxyIdsPS, TEXT("/Plugin/SpCore/SpOverwriteSceneColorWithMeshProxyIds.usf"), TEXT("MainPS"), SF_Pixel);

// Adapted from FHitProxyMeshProcessor in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp.
class FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor : public FMeshPassProcessor
{
public:
    FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor(
        const FScene* scene,
        const FSceneView* view,
        FMeshPassDrawListContext* draw_list_context,
        bool draw_opaque,
        bool draw_translucent,
        float opacity_threshold,
        float depth_bias,
        float slope_scaled_depth_bias) : 
            FMeshPassProcessor(
                EMeshPass::Num,
                scene,
                view->GetFeatureLevel(),
                view,
                draw_list_context)
    {
        SP_ASSERT(draw_opaque != draw_translucent);

        draw_opaque_             = draw_opaque;
        draw_translucent_        = draw_translucent;
        opacity_threshold_       = opacity_threshold;
        depth_bias_              = depth_bias;
        slope_scaled_depth_bias_ = slope_scaled_depth_bias;

        // Opaque and masked geometry has already written its depth in the base pass, and we compute our vertex
        // positions exactly like the base pass does (see SpCore/Shaders/SpOverwriteSceneColorWithMeshProxyIds.usf), so
        // each mesh passes the depth test exactly where it's visible, and we don't need to write depth. Translucent
        // geometry doesn't write depth, so we write depth to resolve overlapping translucent geometry in depth order,
        // see SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
        render_state_.SetBlendState(TStaticBlendState<>::GetRHI());
        if (draw_translucent_) {
            render_state_.SetDepthStencilState(TStaticDepthStencilState<true, CF_DepthNearOrEqual>::GetRHI());
        } else {
            render_state_.SetDepthStencilState(TStaticDepthStencilState<false, CF_DepthNearOrEqual>::GetRHI());
        }
    }

protected:
    // Walk the material's fallback chain until we find a material whose shaders are available, see FHitProxyMeshProcessor::AddMeshBatch(...).
    // Our show-only mesh shaders are only compiled for some materials, so other materials fall back to the default
    // surface material, which covers the same pixels, see shouldCompileOverwriteSceneColorWithShowOnlyMeshProxyIdsShader(...).
    // The chain ends with the default surface material, which is a special engine material, so our shaders are always
    // compiled for it. So if we reach the end of the chain without adding the mesh batch, something has gone wrong. We
    // only draw opaque and masked materials if draw_opaque_ is true, and translucent materials if draw_translucent_ is
    // true, see SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...). If a material
    // falls back to a material with a different blend mode, e.g., the default surface material while its shaders are
    // compiling, then Unreal's renderer draws it with that material too, so we only draw it in the pass that matches
    // the fallback material. The caller fills in the proxy ID fields of shader_element_data.
    template <typename TVertexShader>
    void addMeshBatch(const FMeshBatch& mesh_batch, uint64 batch_element_mask, const FPrimitiveSceneProxy* primitive_scene_proxy, int32 static_mesh_id, FSpOverwriteSceneColorWithMeshProxyIdsShaderElementData& shader_element_data)
    {
        const FMaterialRenderProxy* material_render_proxy = mesh_batch.MaterialRenderProxy;
        while (material_render_proxy) {
            const FMaterial* material = material_render_proxy->GetMaterialNoFallback(FeatureLevel);
            if (material && material->GetRenderingThreadShaderMap()) {
                bool translucent = IsTranslucentBlendMode(*material);
                if ((translucent && !draw_translucent_) || (!translucent && !draw_opaque_)) {
                    return;
                }
                bool added = tryAddMeshBatch<TVertexShader>(mesh_batch, batch_element_mask, primitive_scene_proxy, static_mesh_id, *material_render_proxy, *material, shader_element_data);
                if (added) {
                    return;
                }
            }
            material_render_proxy = material_render_proxy->GetFallback(FeatureLevel);
        }
        SP_ASSERT(false);
    }

private:
    template <typename TVertexShader>
    bool tryAddMeshBatch(
        const FMeshBatch& mesh_batch,
        uint64 batch_element_mask,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        int32 static_mesh_id,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        FSpOverwriteSceneColorWithMeshProxyIdsShaderElementData& shader_element_data)
    {
        FMaterialShaderTypes shader_types;
        shader_types.AddShaderType<TVertexShader>();
        shader_types.AddShaderType<FSpOverwriteSceneColorWithMeshProxyIdsPS>();
        FMaterialShaders shaders;
        if (!material.TryGetShaders(shader_types, mesh_batch.VertexFactory->GetType(), shaders)) {
            return false;
        }

        TMeshProcessorShaders<TVertexShader, FSpOverwriteSceneColorWithMeshProxyIdsPS> pass_shaders;
        shaders.TryGetVertexShader(pass_shaders.VertexShader);
        shaders.TryGetPixelShader(pass_shaders.PixelShader);

        shader_element_data.InitializeMeshMaterialData(ViewIfDynamicMeshCommand, primitive_scene_proxy, mesh_batch, static_mesh_id, false);
        shader_element_data.opacity_threshold_ = opacity_threshold_;
        shader_element_data.depth_bias_ = depth_bias_;
        shader_element_data.slope_scaled_depth_bias_ = slope_scaled_depth_bias_;

        const FMeshDrawingPolicyOverrideSettings override_settings = ComputeMeshOverrideSettings(mesh_batch);
        BuildMeshDrawCommands(
            mesh_batch,
            batch_element_mask,
            primitive_scene_proxy,
            material_render_proxy,
            material,
            render_state_,
            pass_shaders,
            ComputeMeshFillMode(material, override_settings),
            ComputeMeshCullMode(material, override_settings),
            CalculateMeshStaticSortKey(pass_shaders.VertexShader, pass_shaders.PixelShader),
            EMeshPassFeatures::Default,
            shader_element_data);

        return true;
    }

    bool draw_opaque_              = false;
    bool draw_translucent_         = false;
    float opacity_threshold_       = 0.0f;
    float depth_bias_              = 0.0f;
    float slope_scaled_depth_bias_ = 0.0f;

    FMeshPassProcessorRenderState render_state_;
};

class FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsMeshProcessor : public FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor
{
public:
    FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsMeshProcessor(
        const FScene* scene,
        const FSceneView* view,
        FMeshPassDrawListContext* draw_list_context,
        const SpProxyIdRenderState& sp_proxy_id_render_state,
        const FSpProxyIdRenderSettings& sp_proxy_id_render_settings) :
            FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor(
                scene,
                view,
                draw_list_context,
                sp_proxy_id_render_settings.draw_opaque_,
                sp_proxy_id_render_settings.draw_translucent_,
                sp_proxy_id_render_settings.HairOpacityThreshold,
                sp_proxy_id_render_settings.DepthBias,
                sp_proxy_id_render_settings.SlopeScaledDepthBias),
            sp_proxy_id_render_state_(sp_proxy_id_render_state),
            sp_proxy_id_render_settings_(sp_proxy_id_render_settings) {}

    void AddMeshBatch(const FMeshBatch& RESTRICT mesh_batch, uint64 batch_element_mask, const FPrimitiveSceneProxy* RESTRICT primitive_scene_proxy, int32 static_mesh_id = -1) override
    {
        SP_ASSERT(primitive_scene_proxy);

        const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids = sp_proxy_id_render_state_.show_only_components_desc_.prim_id_to_hair_group_proxy_ids_;
        bool skip_unmapped_hair_groups = sp_proxy_id_render_settings_.skip_unmapped_hair_groups_;

        // Each hair cards mesh batch stores its hair group's FHairGroupPublicData as user data (see FHairCardsSceneProxy::CreateMeshBatch(...)
        // in Engine/Plugins/Runtime/HairStrands/Source/HairStrandsCore/Private/GroomComponent.cpp). As in SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...),
        // hair groups that we don't have proxy IDs for map to the reserved ID, which we treat as an error downstream,
        // unless skip_unmapped_hair_groups is true, in which case we don't draw them.
        SP_ASSERT(mesh_batch.Elements.Num() == 1);
        const FHairGroupPublicData* hair_group_public_data = static_cast<const FHairGroupPublicData*>(mesh_batch.Elements[0].VertexFactoryUserData);
        SP_ASSERT(hair_group_public_data);
        uint32_t group_index = hair_group_public_data->GetGroupIndex();
        uint32_t prim_id = primitive_scene_proxy->GetPrimitiveComponentId().PrimIDValue;
        uint32_t reserved_id = ProxyMeshComponentManager::getReservedId();
        uint32_t proxy_id = reserved_id;
        if (Std::containsKey(prim_id_to_proxy_ids, prim_id)) {
            const std::vector<uint32_t>& proxy_ids = prim_id_to_proxy_ids.at(prim_id);
            SP_ASSERT(group_index < proxy_ids.size());
            proxy_id = proxy_ids.at(group_index);
            SP_ASSERT(proxy_id != reserved_id);
        } else if (skip_unmapped_hair_groups) {
            return;
        }

        FSpOverwriteSceneColorWithMeshProxyIdsShaderElementData shader_element_data;
        shader_element_data.proxy_id_ = proxy_id;
        addMeshBatch<FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS>(mesh_batch, batch_element_mask, primitive_scene_proxy, static_mesh_id, shader_element_data);
    }

private:
    const SpProxyIdRenderState& sp_proxy_id_render_state_;
    const FSpProxyIdRenderSettings& sp_proxy_id_render_settings_;
};

class FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsMeshProcessor : public FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor
{
public:
    FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsMeshProcessor(
        const FScene* scene,
        const FSceneView* view,
        FMeshPassDrawListContext* draw_list_context,
        const SpProxyIdRenderState& sp_proxy_id_render_state,
        const FSpProxyIdRenderSettings& sp_proxy_id_render_settings) :
            FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor(
                scene,
                view,
                draw_list_context,
                sp_proxy_id_render_settings.draw_opaque_,
                sp_proxy_id_render_settings.draw_translucent_,
                sp_proxy_id_render_settings.TranslucentOpacityThreshold,
                sp_proxy_id_render_settings.DepthBias,
                sp_proxy_id_render_settings.SlopeScaledDepthBias),
            sp_proxy_id_render_state_(sp_proxy_id_render_state) {}

    void AddMeshBatch(const FMeshBatch& RESTRICT mesh_batch, uint64 batch_element_mask, const FPrimitiveSceneProxy* RESTRICT primitive_scene_proxy, int32 static_mesh_id = -1) override
    {
        SP_ASSERT(primitive_scene_proxy);
        SP_ASSERT(sp_proxy_id_render_state_.mesh_proxy_ids_buffer_.SRV);

        uint32_t prim_id = primitive_scene_proxy->GetPrimitiveComponentId().PrimIDValue;
        const std::map<uint32_t, ShowOnlyMeshDesc>& prim_id_to_show_only_mesh_desc = sp_proxy_id_render_state_.show_only_components_desc_.prim_id_to_show_only_mesh_desc_;
        if (!Std::containsKey(prim_id_to_show_only_mesh_desc, prim_id)) {
            return;
        }

        // Each mesh batch draws one section of one LOD, so we look up its material slot to find its proxy IDs. If we
        // can't find a material slot, e.g., if the mesh has changed since the game thread created its proxy IDs, then
        // we would draw incorrect proxy IDs, so we assert instead. Skeletal meshes don't set LODIndex on their dynamic
        // mesh batches, and only set SegmentIndex if ray tracing is compiled in (see FSkeletalMeshSceneProxy::CreateBaseMeshBatch(...)
        // in Engine/Source/Runtime/Engine/Private/SkeletalMesh.cpp). So we get the LOD from the skeletal mesh object,
        // which is what the scene proxy uses to choose its mesh batches, and we find the section whose first index
        // matches the mesh batch's first index, which CreateBaseMeshBatch(...) always sets. Our show-only meshes only
        // contain non-Nanite skeletal meshes, so any skinned mesh scene proxy here is an FSkeletalMeshSceneProxy.
        const ShowOnlyMeshDesc& show_only_mesh_desc = prim_id_to_show_only_mesh_desc.at(prim_id);
        int32_t lod = mesh_batch.LODIndex;
        int32_t section = mesh_batch.SegmentIndex;
        if (lod == INDEX_NONE && primitive_scene_proxy->IsSkinnedMesh()) {
            const FSkeletalMeshObject* skeletal_mesh_object = static_cast<const FSkeletalMeshSceneProxy*>(primitive_scene_proxy)->GetMeshObject();
            SP_ASSERT(skeletal_mesh_object);
            lod = skeletal_mesh_object->GetLOD();
            const FSkeletalMeshRenderData& skeletal_mesh_render_data = skeletal_mesh_object->GetSkeletalMeshRenderData();
            SP_ASSERT(lod >= 0 && lod < skeletal_mesh_render_data.LODRenderData.Num());
            SP_ASSERT(mesh_batch.Elements.Num() > 0);
            const TArray<FSkelMeshRenderSection>& render_sections = skeletal_mesh_render_data.LODRenderData[lod].RenderSections;
            for (int32_t i = 0; i < render_sections.Num(); i++) {
                if (render_sections[i].BaseIndex == mesh_batch.Elements[0].FirstIndex) {
                    section = i;
                    break;
                }
            }
        }
        SP_ASSERT(lod >= 0 && lod < show_only_mesh_desc.lod_section_material_slots_.size());
        SP_ASSERT(section >= 0 && section < show_only_mesh_desc.lod_section_material_slots_.at(lod).size());
        int32_t material_slot = show_only_mesh_desc.lod_section_material_slots_.at(lod).at(section);
        SP_ASSERT(material_slot >= 0 && material_slot < show_only_mesh_desc.material_slot_proxy_ids_offsets_.size());
        uint32_t proxy_ids_offset = show_only_mesh_desc.material_slot_proxy_ids_offsets_.at(material_slot);
        uint32_t num_proxy_ids = show_only_mesh_desc.material_slot_num_proxy_ids_.at(material_slot);

        // If a material slot has more than one proxy ID, then our shader indexes them by each instance's index in the
        // GPU scene, so each instance must have a proxy ID, e.g., instances must not have been added since the game
        // thread created our proxy IDs, see SpCore/Shaders/SpOverwriteSceneColorWithMeshProxyIds.usf.
        if (num_proxy_ids > 1) {
            const FPrimitiveSceneInfo* primitive_scene_info = primitive_scene_proxy->GetPrimitiveSceneInfo();
            SP_ASSERT(primitive_scene_info);
            SP_ASSERT(primitive_scene_info->GetNumInstanceSceneDataEntries() <= num_proxy_ids);
        }

        FSpOverwriteSceneColorWithMeshProxyIdsShaderElementData shader_element_data;
        shader_element_data.proxy_ids_srv_ = sp_proxy_id_render_state_.mesh_proxy_ids_buffer_.SRV;
        shader_element_data.proxy_ids_offset_ = proxy_ids_offset;
        shader_element_data.num_proxy_ids_ = num_proxy_ids;
        addMeshBatch<FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsVS>(mesh_batch, batch_element_mask, primitive_scene_proxy, static_mesh_id, shader_element_data);
    }

private:
    const SpProxyIdRenderState& sp_proxy_id_render_state_;
};

// AddSimpleMeshPass(...) only fills in InstanceCullingDrawParams.Scene if we pass it an FInstanceCullingManager, which
// isn't available to us, so we bind the Scene uniform buffer ourselves, otherwise our shaders would read whatever was
// previously bound in its slot (see FShader_VirtualTextureMaterialDraw in Engine/Source/Runtime/Renderer/Private/VT/RuntimeVirtualTextureRender.cpp
// for the same pattern).
BEGIN_SHADER_PARAMETER_STRUCT(FSpOverwriteSceneColorWithMeshProxyIdsPassParameters, )
    SHADER_PARAMETER_STRUCT_INCLUDE(FViewShaderParameters, View)
    SHADER_PARAMETER_RDG_UNIFORM_BUFFER(FSceneUniformParameters, Scene)
    SHADER_PARAMETER_STRUCT_INCLUDE(FInstanceCullingDrawParams, InstanceCullingDrawParams)
    RENDER_TARGET_BINDING_SLOTS()
END_SHADER_PARAMETER_STRUCT()

//
// SpProxyIdRenderer
//

ShowOnlyComponentsDesc SpProxyIdRenderer::getShowOnlyComponentsDesc(const std::map<uint32_t, ProxyMeshComponentData>& show_only_components)
{
    ShowOnlyComponentsDesc show_only_components_desc;
    show_only_components_desc.mesh_proxy_ids_.push_back(ProxyMeshComponentManager::getReservedId());

    for (auto& [non_proxy_component_id, proxy_mesh_component_data] : show_only_components) {

        // It is possible for a non-proxy component to be destroyed after its manager has ticked, but before this
        // function is called.
        if (!Unreal::isValid(proxy_mesh_component_data.non_proxy_component_)) {
            continue;
        }

        UPrimitiveComponent* component = Unreal::toPtr(proxy_mesh_component_data.non_proxy_component_);
        uint32_t prim_id = component->GetPrimitiveSceneId().PrimIDValue;

        //
        // Grooms have one color for each hair group, see ProxyMeshComponentManager::createProxyComponents(...) for UGroomComponent.
        //

        if (!proxy_mesh_component_data.hair_group_colors_.empty()) {
            Std::insert(show_only_components_desc.prim_id_to_hair_group_proxy_ids_, prim_id, proxy_mesh_component_data.hair_group_colors_);
        }

        //
        // Mesh components have one color for each material slot (and instance), see ProxyMeshComponentManager::createProxyComponents(...)
        // for mesh components.
        //

        if (proxy_mesh_component_data.material_slot_colors_.empty()) {
            continue;
        }

        // Our renderer indexes each instance's color by the instance's index in the GPU scene, which is different from
        // its instance index if the component has an instance reorder table, e.g., a hierarchical instanced static mesh
        // component, which sorts its instances into a cluster tree (see UInstancedStaticMeshComponent::InstanceReorderTable).
        // So we store each instance's color at its index in the GPU scene, and fill gaps with the reserved ID.

        TArray<int32> instance_reorder_table;
        UInstancedStaticMeshComponent* instanced_static_mesh_component = Cast<UInstancedStaticMeshComponent>(component);
        if (instanced_static_mesh_component) {
            instance_reorder_table = instanced_static_mesh_component->InstanceReorderTable;
        }

        ShowOnlyMeshDesc show_only_mesh_desc;
        show_only_mesh_desc.lod_section_material_slots_ = getLodSectionMaterialSlots(component);

        for (auto& colors : proxy_mesh_component_data.material_slot_colors_) {
            SP_ASSERT(!colors.empty());
            std::vector<uint32_t> render_order_colors;
            if (colors.size() == 1 || instance_reorder_table.IsEmpty()) {
                render_order_colors = colors;
            } else {
                for (int32_t i = 0; i < colors.size() && i < instance_reorder_table.Num(); i++) {
                    int32_t render_index = instance_reorder_table[i];
                    if (render_index != INDEX_NONE) {
                        SP_ASSERT(render_index >= 0);
                        if (render_index >= render_order_colors.size()) {
                            render_order_colors.resize(render_index + 1, ProxyMeshComponentManager::getReservedId());
                        }
                        render_order_colors.at(render_index) = colors.at(i);
                    }
                }
                if (render_order_colors.empty()) {
                    render_order_colors.push_back(ProxyMeshComponentManager::getReservedId());
                }
            }
            show_only_mesh_desc.material_slot_proxy_ids_offsets_.push_back(static_cast<uint32_t>(show_only_components_desc.mesh_proxy_ids_.size()));
            show_only_mesh_desc.material_slot_num_proxy_ids_.push_back(static_cast<uint32_t>(render_order_colors.size()));
            show_only_components_desc.mesh_proxy_ids_.insert(show_only_components_desc.mesh_proxy_ids_.end(), render_order_colors.begin(), render_order_colors.end());
        }

        Std::insert(show_only_components_desc.prim_id_to_show_only_mesh_desc_, prim_id, std::move(show_only_mesh_desc));
    }

    return show_only_components_desc;
}

void SpProxyIdRenderer::updateSpProxyIdRenderState_RenderThread(
    FRHICommandListBase& rhi_command_list,
    SpProxyIdRenderState& sp_proxy_id_render_state,
    ShowOnlyComponentsDesc&& show_only_components_desc,
    const FSpProxyIdRenderSettings& sp_proxy_id_render_settings)
{
    SP_ASSERT(!show_only_components_desc.mesh_proxy_ids_.empty());
    SP_ASSERT(show_only_components_desc.mesh_proxy_ids_.at(0) == ProxyMeshComponentManager::getReservedId());

    // We only upload proxy IDs when they change, which is rare. The RHI defers deleting our previous buffer until the
    // GPU is done with it. RHI resources store a raw pointer to their name, so we use TEXT(...) instead of Unreal::toTCharPtr(...),
    // see overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    if (!sp_proxy_id_render_state.mesh_proxy_ids_buffer_.SRV || show_only_components_desc.mesh_proxy_ids_ != sp_proxy_id_render_state.show_only_components_desc_.mesh_proxy_ids_) {
        TResourceArray<uint32> mesh_proxy_ids;
        mesh_proxy_ids.Append(show_only_components_desc.mesh_proxy_ids_.data(), show_only_components_desc.mesh_proxy_ids_.size());
        sp_proxy_id_render_state.mesh_proxy_ids_buffer_.Initialize(
            rhi_command_list, TEXT("SpShowOnlyMeshesProxyIds"), sizeof(uint32_t), static_cast<uint32_t>(show_only_components_desc.mesh_proxy_ids_.size()), PF_R32_UINT, BUF_None, &mesh_proxy_ids);
    }

    sp_proxy_id_render_state.show_only_components_desc_ = std::move(show_only_components_desc);
    sp_proxy_id_render_state.sp_proxy_id_render_settings_ = sp_proxy_id_render_settings;
}

void SpProxyIdRenderer::postRenderBasePassDeferred_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FRenderTargetBindingSlots& render_targets,
    SpProxyIdRenderState& sp_proxy_id_render_state)
{
    storePreHairStrandsSceneColor_RenderThread(graph_builder, view, render_targets, sp_proxy_id_render_state);
}

void SpProxyIdRenderer::prePostProcessPass_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FPostProcessingInputs& inputs,
    const SpProxyIdRenderState& sp_proxy_id_render_state)
{
    overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(graph_builder, view, inputs, sp_proxy_id_render_state);
}

void SpProxyIdRenderer::storePreHairStrandsSceneColor_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FRenderTargetBindingSlots& render_targets,
    SpProxyIdRenderState& sp_proxy_id_render_state)
{
    // Unreal's renderer composites hair into scene color after the base pass and before post-processing (see FDeferredShadingSceneRenderer::Render(...)
    // in Engine/Source/Runtime/Renderer/Private/DeferredShadingRenderer.cpp), so we copy scene color here, and overwriteSceneColorWithHairStrandProxyIds_RenderThread(...)
    // uses our copy for hair pixels whose coverage is below the threshold. We only need our copy if the view contains
    // hair strands.
    if (sp_proxy_id_render_state.sp_proxy_id_render_settings_.HairCoverageThreshold == 0.0f || !hasHairStrands_RenderThread(view)) {
        return;
    }

    FRDGTextureRef scene_color = render_targets[0].GetTexture();
    SP_ASSERT(scene_color);
    SP_ASSERT(scene_color->Desc.NumSamples == 1);

    // RDG resources store a raw pointer to their name, so we use TEXT(...) instead of Unreal::toTCharPtr(...), see overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    FRDGTextureRef pre_hair_strands_scene_color = graph_builder.CreateTexture(scene_color->Desc, TEXT("SpPreHairStrandsSceneColor"));
    AddCopyTexturePass(graph_builder, scene_color, pre_hair_strands_scene_color);

    // Opaque and masked show-only meshes and hair cards are lit like any other opaque geometry, so they aren't proxy IDs
    // in our copy yet. We draw them here, so low-coverage hair pixels in front of them get their proxy IDs. Translucent
    // show-only meshes and hair cards are rendered after hair strands, so they don't belong in our copy.
    FRDGTextureRef scene_depth = render_targets.DepthStencil.GetTexture();

    FSpProxyIdRenderSettings sp_proxy_id_render_settings = sp_proxy_id_render_state.sp_proxy_id_render_settings_;
    sp_proxy_id_render_settings.draw_opaque_ = true;
    sp_proxy_id_render_settings.draw_translucent_ = false;

    // Draw opaque and masked show-only meshes into our pre-hair-strands copy of scene color.
    overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(graph_builder, view, sp_proxy_id_render_state, sp_proxy_id_render_settings, pre_hair_strands_scene_color, scene_depth);

    // Draw opaque and masked hair cards and hair meshes into our pre-hair-strands copy of scene color.
    overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(graph_builder, view, sp_proxy_id_render_state, sp_proxy_id_render_settings, pre_hair_strands_scene_color, scene_depth);

    // pre_hair_strands_scene_color belongs to graph_builder, so it must not be used after graph_builder executes.
    Std::insert(sp_proxy_id_render_state.pre_hair_strands_scene_colors_, &view, pre_hair_strands_scene_color);
    graph_builder.AddPostExecuteCallback([&sp_proxy_id_render_state, &view]() -> void {
        Std::remove(sp_proxy_id_render_state.pre_hair_strands_scene_colors_, &view);
    });
}

void SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FPostProcessingInputs& inputs,
    const SpProxyIdRenderState& sp_proxy_id_render_state)
{
    // We draw in the same order as Unreal's renderer: opaque and masked show-only meshes and hair cards, then hair
    // strands, which overwrite opaque and masked geometry behind them, then translucent show-only meshes and hair
    // cards, which overwrite hair strands behind them.
    const FSceneTextureUniformParameters* scene_textures = inputs.SceneTextures->GetContents();
    SP_ASSERT(scene_textures);
    FRDGTextureRef scene_color = scene_textures->SceneColorTexture;
    FRDGTextureRef scene_depth = scene_textures->SceneDepthTexture;

    FSpProxyIdRenderSettings sp_proxy_id_render_settings = sp_proxy_id_render_state.sp_proxy_id_render_settings_;
    sp_proxy_id_render_settings.draw_opaque_ = true;
    sp_proxy_id_render_settings.draw_translucent_ = false;

    // Draw opaque and masked show-only meshes into the actual scene color.
    overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(graph_builder, view, sp_proxy_id_render_state, sp_proxy_id_render_settings, scene_color, scene_depth);

    // Draw opaque and masked hair cards and hair meshes into the actual scene color.
    overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(graph_builder, view, sp_proxy_id_render_state, sp_proxy_id_render_settings, scene_color, scene_depth);

    // Draw hair strands into the actual scene color.
    overwriteSceneColorWithHairStrandProxyIds_RenderThread(graph_builder, view, sp_proxy_id_render_state, scene_color);

    // We only pay for our translucent passes, including their depth copy, if there is translucent geometry to draw.
    bool has_translucent_show_only_meshes = hasTranslucentShowOnlyMeshes_RenderThread(view, sp_proxy_id_render_state);
    bool has_translucent_hair_cards = hasTranslucentHairCards_RenderThread(view);
    if (!has_translucent_show_only_meshes && !has_translucent_hair_cards) {
        return;
    }

    // Unreal's renderer would draw translucent geometry with its own lit materials, blending it into the proxy IDs
    // behind it, and we don't overwrite pixels whose opacity is at or below our opacity thresholds, so the Translucency
    // show flag must be disabled in scene captures (see engine_show_flag_settings["sp_proxy_ids"] in editor/create_asset_bp_camera_sensor.py).
    // We allow it in the viewport, where blending is harmless, see ASpProxyIdsComponentManagerVisualizer.
    SP_ASSERT(view.Family);
    if (view.bIsSceneCapture) {
        SP_ASSERT(!view.Family->EngineShowFlags.Translucency);
    }

    // Translucent geometry writes depth, so overlapping translucent show-only meshes and hair cards are resolved in
    // depth order, and pixels whose opacity is at or below our opacity thresholds are discarded, so they don't write
    // depth. Translucent show-only meshes and hair cards share the same depth, so they are also resolved against each
    // other in depth order. We write to a copy of scene_depth, because Unreal's renderer doesn't expect translucent
    // geometry in scene depth. RDG resources store a raw pointer to their name, so we use TEXT(...) instead of Unreal::toTCharPtr(...),
    // see overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    SP_ASSERT(scene_depth->Desc.NumSamples == 1);
    FRDGTextureRef translucent_scene_depth = graph_builder.CreateTexture(scene_depth->Desc, TEXT("SpTranslucentProxyIdsSceneDepth"));
    AddCopyTexturePass(graph_builder, scene_depth, translucent_scene_depth);

    sp_proxy_id_render_settings.draw_opaque_ = false;
    sp_proxy_id_render_settings.draw_translucent_ = true;

    // Draw translucent show-only meshes into the actual scene color.
    if (has_translucent_show_only_meshes) {
        overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(graph_builder, view, sp_proxy_id_render_state, sp_proxy_id_render_settings, scene_color, translucent_scene_depth);
    }

    // Draw translucent hair cards and hair meshes into the actual scene color, using the same depth copy as translucent
    // show-only meshes.
    if (has_translucent_hair_cards) {
        overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(graph_builder, view, sp_proxy_id_render_state, sp_proxy_id_render_settings, scene_color, translucent_scene_depth);
    }
}

void SpProxyIdRenderer::overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpProxyIdRenderState& sp_proxy_id_render_state,
    const FSpProxyIdRenderSettings& sp_proxy_id_render_settings,
    FRDGTextureRef scene_color,
    FRDGTextureRef scene_depth)
{
    bool draw_opaque              = sp_proxy_id_render_settings.draw_opaque_;
    bool draw_translucent         = sp_proxy_id_render_settings.draw_translucent_;
    float opacity_threshold       = sp_proxy_id_render_settings.TranslucentOpacityThreshold;
    float depth_bias              = sp_proxy_id_render_settings.DepthBias;
    float slope_scaled_depth_bias = sp_proxy_id_render_settings.SlopeScaledDepthBias;

    SP_ASSERT(scene_color);
    SP_ASSERT(scene_depth);
    SP_ASSERT(draw_opaque != draw_translucent);
    SP_ASSERT(opacity_threshold >= 0.0f && opacity_threshold <= 1.0f);
    SP_ASSERT(depth_bias >= 0.0f);
    SP_ASSERT(slope_scaled_depth_bias >= 0.0f);

    if (sp_proxy_id_render_state.show_only_components_desc_.prim_id_to_show_only_mesh_desc_.empty()) {
        return;
    }
    SP_ASSERT(sp_proxy_id_render_state.mesh_proxy_ids_buffer_.SRV);

    // The visibility maps and dynamic mesh elements are only available on FViewInfo, which is a renderer-private type,
    // see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    SP_ASSERT(view_info.Family);
    SP_ASSERT(view_info.Family->Scene);

    const FScene* scene = view_info.Family->Scene->GetRenderScene();
    SP_ASSERT(scene);

    // See overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...). Must match the outputs of MainPS(...) in SpCore/Shaders/SpOverwriteSceneColorWithMeshProxyIds.usf.
    FSpOverwriteSceneColorWithMeshProxyIdsPassParameters* parameters = graph_builder.AllocParameters<FSpOverwriteSceneColorWithMeshProxyIdsPassParameters>();

    parameters->View.View          = view_info.ViewUniformBuffer;
    parameters->View.InstancedView = view_info.GetInstancedViewUniformBuffer();
    parameters->Scene              = GetSceneUniformBufferRef(graph_builder, view_info);
    parameters->RenderTargets[0]   = FRenderTargetBinding(scene_color, ERenderTargetLoadAction::ELoad);
    if (draw_translucent) {
        parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_depth, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthWrite_StencilNop);
    } else {
        parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_depth, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthRead_StencilNop);
    }
    SP_ASSERT(parameters->Scene);

    // We draw exactly the mesh batches that Unreal's renderer drew in its base pass (or would have drawn in its
    // translucency pass) for this view, i.e., the static mesh batches whose bits are set in StaticMeshVisibilityMap,
    // which accounts for LOD selection, and the dynamic mesh elements that are rendered in the main pass, e.g., for
    // skeletal meshes (see ComputeAndMarkRelevanceForViewParallel(...) in Engine/Source/Runtime/Renderer/Private/SceneVisibility.cpp,
    // and the shadow depth pass in Engine/Source/Runtime/Renderer/Private/ShadowSetup.cpp for the same pattern).
    // Disabling the Translucency show flag doesn't affect visibility, so translucent mesh batches are still visible. FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor
    // ignores mesh batches that don't match draw_opaque and draw_translucent. AddSimpleMeshPass(...) calls our lambda
    // immediately, so it's safe to capture by reference.
    AddSimpleMeshPass(
        graph_builder, parameters, scene, view_info, nullptr, RDG_EVENT_NAME("SpOverwriteSceneColorWithShowOnlyMeshProxyIds"), view_info.ViewRect,
        [&view_info, scene, &sp_proxy_id_render_state, &sp_proxy_id_render_settings](FDynamicPassMeshDrawListContext* draw_list_context) -> void {
            FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsMeshProcessor mesh_processor(scene, &view_info, draw_list_context, sp_proxy_id_render_state, sp_proxy_id_render_settings);
            const std::map<uint32_t, ShowOnlyMeshDesc>& prim_id_to_show_only_mesh_desc = sp_proxy_id_render_state.show_only_components_desc_.prim_id_to_show_only_mesh_desc_;

            for (FSceneSetBitIterator itr(view_info.PrimitiveVisibilityMap); itr; ++itr) {
                int32_t primitive_index = itr.GetIndex();
                uint32_t prim_id = scene->PrimitiveComponentIds[primitive_index].PrimIDValue;
                if (!Std::containsKey(prim_id_to_show_only_mesh_desc, prim_id)) {
                    continue;
                }
                const FPrimitiveSceneInfo* primitive_scene_info = scene->Primitives[primitive_index];
                SP_ASSERT(primitive_scene_info);
                for (const FStaticMeshBatch& static_mesh_batch : primitive_scene_info->StaticMeshes) {
                    if (static_mesh_batch.bUseForMaterial && view_info.StaticMeshVisibilityMap[static_mesh_batch.Id]) {
                        mesh_processor.AddMeshBatch(static_mesh_batch, ~0ull, primitive_scene_info->Proxy, static_mesh_batch.Id);
                    }
                }
            }

            // FSpOverwriteSceneColorWithShowOnlyMeshProxyIdsMeshProcessor::AddMeshBatch(...) ignores primitives that
            // aren't show-only meshes.
            for (auto& mesh_batch_and_relevance : view_info.DynamicMeshElements) {
                SP_ASSERT(mesh_batch_and_relevance.Mesh);
                if (mesh_batch_and_relevance.Mesh->bUseForMaterial && mesh_batch_and_relevance.GetRenderInMainPass()) {
                    mesh_processor.AddMeshBatch(*mesh_batch_and_relevance.Mesh, ~0ull, mesh_batch_and_relevance.PrimitiveSceneProxy);
                }
            }
        });
}

void SpProxyIdRenderer::overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpProxyIdRenderState& sp_proxy_id_render_state,
    const FSpProxyIdRenderSettings& sp_proxy_id_render_settings,
    FRDGTextureRef scene_color,
    FRDGTextureRef scene_depth)
{
    bool draw_opaque              = sp_proxy_id_render_settings.draw_opaque_;
    bool draw_translucent         = sp_proxy_id_render_settings.draw_translucent_;
    float opacity_threshold       = sp_proxy_id_render_settings.HairOpacityThreshold;
    float depth_bias              = sp_proxy_id_render_settings.DepthBias;
    float slope_scaled_depth_bias = sp_proxy_id_render_settings.SlopeScaledDepthBias;

    SP_ASSERT(scene_color);
    SP_ASSERT(scene_depth);
    SP_ASSERT(draw_opaque != draw_translucent);
    SP_ASSERT(opacity_threshold >= 0.0f && opacity_threshold <= 1.0f);
    SP_ASSERT(depth_bias >= 0.0f);
    SP_ASSERT(slope_scaled_depth_bias >= 0.0f);

    // HairCardsMeshElements is only available on FViewInfo, which is a renderer-private type, see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    if (view_info.HairCardsMeshElements.IsEmpty()) {
        return;
    }

    SP_ASSERT(view_info.Family);
    SP_ASSERT(view_info.Family->Scene);

    const FScene* scene = view_info.Family->Scene->GetRenderScene();
    SP_ASSERT(scene);

    // FViewInfo::GetShaderParameters() isn't exported from the Renderer module, so we fill in FViewShaderParameters
    // ourselves (see FViewInfo::GetShaderParameters() in Engine/Source/Runtime/Renderer/Private/SceneRendering.cpp).
    // Must match the outputs of MainPS(...) in SpCore/Shaders/SpOverwriteSceneColorWithMeshProxyIds.usf.
    FSpOverwriteSceneColorWithMeshProxyIdsPassParameters* parameters = graph_builder.AllocParameters<FSpOverwriteSceneColorWithMeshProxyIdsPassParameters>();

    parameters->View.View          = view_info.ViewUniformBuffer;
    parameters->View.InstancedView = view_info.GetInstancedViewUniformBuffer();
    parameters->Scene              = GetSceneUniformBufferRef(graph_builder, view_info);
    parameters->RenderTargets[0]   = FRenderTargetBinding(scene_color, ERenderTargetLoadAction::ELoad);
    SP_ASSERT(parameters->Scene);

    // Translucent geometry writes depth, see overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...).
    if (draw_translucent) {
        parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_depth, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthWrite_StencilNop);
    } else {
        parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_depth, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthRead_StencilNop);
    }

    // AddSimpleMeshPass(...) calls our lambda immediately, so it's safe to capture by reference.
    AddSimpleMeshPass(
        graph_builder, parameters, scene, view_info, nullptr, RDG_EVENT_NAME("SpOverwriteSceneColorWithHairCardAndMeshProxyIds"), view_info.ViewRect,
        [&view_info, scene, &sp_proxy_id_render_state, &sp_proxy_id_render_settings](FDynamicPassMeshDrawListContext* draw_list_context) -> void {
            FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsMeshProcessor mesh_processor(scene, &view_info, draw_list_context, sp_proxy_id_render_state, sp_proxy_id_render_settings);
            for (auto& mesh_batch_and_relevance : view_info.HairCardsMeshElements) {
                SP_ASSERT(mesh_batch_and_relevance.Mesh);
                mesh_processor.AddMeshBatch(*mesh_batch_and_relevance.Mesh, ~0ull, mesh_batch_and_relevance.PrimitiveSceneProxy);
            }
        });
}

void SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpProxyIdRenderState& sp_proxy_id_render_state,
    FRDGTextureRef scene_color)
{
    SP_ASSERT(scene_color);

    const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids = sp_proxy_id_render_state.show_only_components_desc_.prim_id_to_hair_group_proxy_ids_;
    float coverage_threshold       = sp_proxy_id_render_state.sp_proxy_id_render_settings_.HairCoverageThreshold;
    bool skip_unmapped_hair_groups = sp_proxy_id_render_state.sp_proxy_id_render_settings_.skip_unmapped_hair_groups_;

    // FHairStrandsViewData is only available on FViewInfo, which is a renderer-private type. Unreal's renderer always
    // passes an FViewInfo to FSceneViewExtensionBase::PrePostProcessPass_RenderThread(...) (see FDeferredShadingSceneRenderer::Render(...)
    // in Engine/Source/Runtime/Renderer/Private/DeferredShadingRenderer.cpp).
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    if (!view_info.HairStrandsViewData.bIsValid || !hasHairStrands_RenderThread(view)) {
        return;
    }

    const FHairStrandsVisibilityData& visibility_data = view_info.HairStrandsViewData.VisibilityData;
    SP_ASSERT(visibility_data.NodeIndex);
    SP_ASSERT(visibility_data.NodeVisData);
    SP_ASSERT(visibility_data.TileData.IsValid());

    // NodeIndex is only cleared inside hair tiles, so outside hair tiles it can contain stale data from previously
    // rendered views (see AddHairVisibilityControlPointIdCompactionPass(...) in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsVisibility.cpp).
    // So we only draw hair tiles, following AddClearGraphicPass(...) in the same file.
    const FHairStrandsTiles::ETileType tile_type = FHairStrandsTiles::ETileType::HairAll;
    const FHairStrandsTiles& tile_data = visibility_data.TileData;

    // The engine assigns a sequential MaterialId to each hair group in our view (see InternalUpdateMacroGroup(...) in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsMacroGroup.cpp),
    // and stores it in each hair sample, so we build a table that maps each MaterialId to a proxy ID. When rendering
    // proxy IDs, we only render the components in our proxy mesh component manager's show-only lists (see the comment
    // above ProxyMeshComponentManagerClass in SpSceneCaptureComponent2D.h), so every hair group that produces visible
    // samples should have a proxy ID. Hair groups that we don't have proxy IDs for, e.g., hair groups that are only
    // visible in shadow views, which don't have an FPrimitiveSceneProxy, map to the reserved ID. We don't expect these
    // hair groups to produce visible samples, so if the reserved ID appears in our output, we treat it as an error
    // downstream. If skip_unmapped_hair_groups is true, these hair groups map to s_skipped_hair_group_id instead, and
    // our pixel shader doesn't overwrite pixels where they have the highest coverage. Each hair sample only stores the
    // lower 8 bits of its MaterialId (see PackHairVisControlPointMaterialId(...) in Engine/Shaders/Private/HairStrands/HairStrandsVisibilityCommon.ush),
    // so if our view contains more than 256 hair groups, multiple hair groups share the same MaterialId in each hair
    // sample. This is a limitation of the engine's hair rendering, i.e., the engine applies the wrong materials in this
    // case, so we assert that it doesn't happen.

    const uint32_t num_material_ids = 256;
    const uint32_t reserved_id = ProxyMeshComponentManager::getReservedId();
    uint32_t unmapped_id = reserved_id;
    if (skip_unmapped_hair_groups) {
        unmapped_id = s_skipped_hair_group_id;
    }
    std::vector<uint32_t> material_id_to_proxy_id(num_material_ids, reserved_id);
    int32_t num_hair_groups = 0;
    for (auto& macro_group_data : view_info.HairStrandsViewData.MacroGroupDatas) {
        for (auto& primitive_info : macro_group_data.PrimitivesInfos) {
            SP_ASSERT(primitive_info.MaterialId < num_material_ids);
            uint32_t proxy_id = unmapped_id;
            if (primitive_info.PrimitiveSceneProxy) {
                uint32_t prim_id = primitive_info.PrimitiveSceneProxy->GetPrimitiveComponentId().PrimIDValue;
                if (Std::containsKey(prim_id_to_proxy_ids, prim_id)) {
                    const std::vector<uint32_t>& proxy_ids = prim_id_to_proxy_ids.at(prim_id);
                    SP_ASSERT(primitive_info.GroupIndex < proxy_ids.size());
                    proxy_id = proxy_ids.at(primitive_info.GroupIndex);
                    SP_ASSERT(proxy_id != reserved_id);
                }
            }
            SP_ASSERT(material_id_to_proxy_id.at(primitive_info.MaterialId) == reserved_id);
            material_id_to_proxy_id.at(primitive_info.MaterialId) = proxy_id;
            num_hair_groups++;
        }
    }

    if (num_hair_groups == 0) {
        return;
    }

    // We use TEXT(...) instead of Unreal::toTCharPtr(...) here, because RDG resources store a raw pointer to their name
    // (see FRDGResource::Name in Engine/Source/Runtime/RenderCore/Public/RenderGraphResources.h), and Unreal::toTCharPtr(...)
    // returns a temporary object that would be destroyed at the end of this statement.
    FRDGBufferRef proxy_ids_buffer =
        CreateStructuredBuffer(
            graph_builder, TEXT("SpHairStrandsProxyIds"), sizeof(uint32_t), static_cast<uint32_t>(material_id_to_proxy_id.size()), material_id_to_proxy_id.data(), material_id_to_proxy_id.size()*sizeof(uint32_t));

    // Must match the outputs of MainPS(...) in SpCore/Shaders/SpOverwriteSceneColorWithHairStrandProxyIds.usf.
    FSpOverwriteSceneColorWithHairStrandProxyIdsPS::FParameters* parameters = graph_builder.AllocParameters<FSpOverwriteSceneColorWithHairStrandProxyIdsPS::FParameters>();
    parameters->TileData.ViewMin            = view_info.ViewRect.Min;
    parameters->TileData.bRectPrimitive     = tile_data.bRectPrimitive;
    parameters->TileData.TileType           = static_cast<uint32>(tile_type);
    parameters->TileData.ViewInvSize        = FVector2f(1.0f/view_info.ViewRect.Width(), 1.0f/view_info.ViewRect.Height());
    parameters->TileData.TileDataBuffer     = tile_data.GetTileBufferSRV(tile_type);
    parameters->TileData.TileIndirectBuffer = tile_data.TileIndirectDrawBuffer;
    parameters->View                        = view_info.ViewUniformBuffer;
    parameters->NodeIndex                   = visibility_data.NodeIndex;
    parameters->NodeVisData                 = graph_builder.CreateSRV(visibility_data.NodeVisData);
    parameters->SpProxyIds                  = graph_builder.CreateSRV(proxy_ids_buffer);
    parameters->RenderTargets[0]            = FRenderTargetBinding(scene_color, ERenderTargetLoadAction::ELoad);

    // A hair pixel's coverage is the fraction of the pixel covered by hair, i.e., the opacity with which Unreal's
    // renderer composites hair over the scene, so pixels with low coverage are mostly whatever is behind the hair. Our
    // pixel shader compares the fraction of the pixel covered by the winning hair group against the threshold. We
    // compile the coverage test into a separate permutation, so the default case doesn't need any extra textures.
    SP_ASSERT(coverage_threshold >= 0.0f && coverage_threshold <= 1.0f);
    bool use_coverage_threshold = coverage_threshold > 0.0f;
    if (use_coverage_threshold) {
        SP_ASSERT(visibility_data.CoverageTexture);
        SP_ASSERT(Std::containsKey(sp_proxy_id_render_state.pre_hair_strands_scene_colors_, &view));
        parameters->SpCoverageThreshold        = coverage_threshold;
        parameters->CoverageTexture            = visibility_data.CoverageTexture;
        parameters->SpPreHairStrandsSceneColor = sp_proxy_id_render_state.pre_hair_strands_scene_colors_.at(&view);
    }

    FSpOverwriteSceneColorWithHairStrandProxyIdsPS::FPermutationDomain permutation_vector;
    permutation_vector.Set<FSpOverwriteSceneColorWithHairStrandProxyIdsPS::FUseCoverageThreshold>(use_coverage_threshold);

    TShaderMapRef<FSpHairTilePassVS> vertex_shader(view_info.ShaderMap);
    TShaderMapRef<FSpOverwriteSceneColorWithHairStrandProxyIdsPS> pixel_shader(view_info.ShaderMap, permutation_vector);
    const FIntRect view_rect = view_info.ViewRect;

    graph_builder.AddPass(
        RDG_EVENT_NAME("SpOverwriteSceneColorWithHairStrandProxyIds"),
        parameters,
        ERDGPassFlags::Raster,
        [parameters, vertex_shader, pixel_shader, view_rect, tile_type](FRHICommandList& rhi_command_list) -> void {
            FGraphicsPipelineStateInitializer graphics_pso_init;
            rhi_command_list.ApplyCachedRenderTargets(graphics_pso_init);
            graphics_pso_init.BlendState                            = TStaticBlendState<>::GetRHI();
            graphics_pso_init.RasterizerState                       = TStaticRasterizerState<>::GetRHI();
            graphics_pso_init.DepthStencilState                     = TStaticDepthStencilState<false, CF_Always>::GetRHI();
            graphics_pso_init.BoundShaderState.VertexDeclarationRHI = GFilterVertexDeclaration.VertexDeclarationRHI;
            graphics_pso_init.BoundShaderState.VertexShaderRHI      = vertex_shader.GetVertexShader();
            graphics_pso_init.BoundShaderState.PixelShaderRHI       = pixel_shader.GetPixelShader();
            graphics_pso_init.PrimitiveType                         = PT_TriangleList;
            if (parameters->TileData.bRectPrimitive > 0) {
                graphics_pso_init.PrimitiveType = PT_RectList;
            }
            SetGraphicsPipelineState(rhi_command_list, graphics_pso_init, 0);

            rhi_command_list.SetViewport(view_rect.Min.X, view_rect.Min.Y, 0.0f, view_rect.Max.X, view_rect.Max.Y, 1.0f);
            SetShaderParameters(rhi_command_list, vertex_shader, vertex_shader.GetVertexShader(), parameters->TileData);
            SetShaderParameters(rhi_command_list, pixel_shader, pixel_shader.GetPixelShader(), *parameters);
            rhi_command_list.SetStreamSource(0, nullptr, 0);
            rhi_command_list.DrawPrimitiveIndirect(parameters->TileData.TileIndirectBuffer->GetRHI(), FHairStrandsTiles::GetIndirectDrawArgOffset(tile_type));
        });
}

std::vector<std::vector<int32_t>> SpProxyIdRenderer::getLodSectionMaterialSlots(UPrimitiveComponent* component)
{
    SP_ASSERT(component);

    std::vector<std::vector<int32_t>> lod_section_material_slots;

    //
    // Each section of each LOD of a static mesh is rendered with the material slot stored in the section, see FStaticMeshSceneProxy::GetMeshElement(...)
    // in Engine/Source/Runtime/Engine/Private/StaticMeshRender.cpp. Spline, instanced, and hierarchical instanced
    // static mesh components are all static mesh components.
    //

    UStaticMeshComponent* static_mesh_component = Cast<UStaticMeshComponent>(component);
    if (static_mesh_component) {
        UStaticMesh* static_mesh = static_mesh_component->GetStaticMesh();
        if (!static_mesh || !static_mesh->GetRenderData()) {
            return lod_section_material_slots;
        }
        for (auto& lod_resources : static_mesh->GetRenderData()->LODResources) {
            std::vector<int32_t> section_material_slots;
            for (auto& section : lod_resources.Sections) {
                section_material_slots.push_back(section.MaterialIndex);
            }
            lod_section_material_slots.push_back(std::move(section_material_slots));
        }
        return lod_section_material_slots;
    }

    //
    // Each section of each LOD of a skeletal mesh is rendered with the material slot stored in the section, unless the
    // LOD remaps it, see FSkeletalMeshSceneProxy::FSkeletalMeshSceneProxy(...) in Engine/Source/Runtime/Engine/Private/SkeletalMesh.cpp.
    //

    USkeletalMeshComponent* skeletal_mesh_component = Cast<USkeletalMeshComponent>(component);
    SP_ASSERT(skeletal_mesh_component);
    USkeletalMesh* skeletal_mesh = skeletal_mesh_component->GetSkeletalMeshAsset();
    if (!skeletal_mesh || !skeletal_mesh->GetResourceForRendering()) {
        return lod_section_material_slots;
    }
    FSkeletalMeshRenderData* render_data = skeletal_mesh->GetResourceForRendering();
    for (int32_t lod = 0; lod < render_data->LODRenderData.Num(); lod++) {
        const FSkeletalMeshLODInfo* lod_info = skeletal_mesh->GetLODInfo(lod);
        SP_ASSERT(lod_info);
        std::vector<int32_t> section_material_slots;
        for (int32_t section = 0; section < render_data->LODRenderData[lod].RenderSections.Num(); section++) {
            int32_t material_slot = render_data->LODRenderData[lod].RenderSections[section].MaterialIndex;
            if (section < lod_info->LODMaterialMap.Num() && skeletal_mesh->IsValidMaterialIndex(lod_info->LODMaterialMap[section])) {
                material_slot = FMath::Clamp(lod_info->LODMaterialMap[section], 0, skeletal_mesh->GetNumMaterials());
            }
            section_material_slots.push_back(material_slot);
        }
        lod_section_material_slots.push_back(std::move(section_material_slots));
    }
    return lod_section_material_slots;
}

bool SpProxyIdRenderer::hasHairStrands_RenderThread(const FSceneView& view)
{
    // HairStrandsMeshElements is only available on FViewInfo, which is a renderer-private type, see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    // HairStrandsMeshElements contains the hair strands that are visible in view. Unreal's renderer can compute hair
    // strands visibility even if HairStrandsMeshElements is empty, e.g., for hair strands that are only visible in
    // shadow views (see FHairStrandsMacroGroupData and CreateHairStrandsMacroGroups(...) in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsMacroGroup.cpp),
    // but in this case, there are no hair strands pixels in view.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);
    return !view_info.HairStrandsMeshElements.IsEmpty();
}

bool SpProxyIdRenderer::hasTranslucentShowOnlyMeshes_RenderThread(const FSceneView& view, const SpProxyIdRenderState& sp_proxy_id_render_state)
{
    // The visibility and relevance maps are only available on FViewInfo, which is a renderer-private type, see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    const std::map<uint32_t, ShowOnlyMeshDesc>& prim_id_to_show_only_mesh_desc = sp_proxy_id_render_state.show_only_components_desc_.prim_id_to_show_only_mesh_desc_;
    if (prim_id_to_show_only_mesh_desc.empty()) {
        return false;
    }

    SP_ASSERT(view_info.Family);
    SP_ASSERT(view_info.Family->Scene);

    const FScene* scene = view_info.Family->Scene->GetRenderScene();
    SP_ASSERT(scene);

    for (FSceneSetBitIterator itr(view_info.PrimitiveVisibilityMap); itr; ++itr) {
        int32_t primitive_index = itr.GetIndex();
        uint32_t prim_id = scene->PrimitiveComponentIds[primitive_index].PrimIDValue;
        if (view_info.PrimitiveViewRelevanceMap[primitive_index].HasTranslucency() && Std::containsKey(prim_id_to_show_only_mesh_desc, prim_id)) {
            return true;
        }
    }
    return false;
}

bool SpProxyIdRenderer::hasTranslucentHairCards_RenderThread(const FSceneView& view)
{
    // HairCardsMeshElements is only available on FViewInfo, which is a renderer-private type, see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...).
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    // We check each mesh batch's material the same way FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsMeshProcessor::AddMeshBatch(...)
    // does, i.e., if a material's shaders aren't available, it falls back to the default material, which is opaque.
    for (auto& mesh_batch_and_relevance : view_info.HairCardsMeshElements) {
        SP_ASSERT(mesh_batch_and_relevance.Mesh);
        SP_ASSERT(mesh_batch_and_relevance.Mesh->MaterialRenderProxy);
        const FMaterial& material = mesh_batch_and_relevance.Mesh->MaterialRenderProxy->GetIncompleteMaterialWithFallback(view_info.GetFeatureLevel());
        if (IsTranslucentBlendMode(material)) {
            return true;
        }
    }
    return false;
}
