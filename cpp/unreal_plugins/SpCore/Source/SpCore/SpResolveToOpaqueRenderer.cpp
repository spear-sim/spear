//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpResolveToOpaqueRenderer.h"

#include <stdint.h> // int32_t, uint32_t

#include <array>
#include <map>
#include <set>
#include <string>

#include <CommonRenderResources.h>             // GFilterVertexDeclaration
#include <CustomDepthRendering.h>              // FCustomDepthTextures
#include <DataDrivenShaderPlatformInfo.h>      // IsFeatureLevelSupported, IsOpenGLPlatform
#include <GlobalShader.h>                      // FGlobalShaderPermutationParameters, IMPLEMENT_GLOBAL_SHADER
#include <HairStrandsInterface.h>              // EHairStrandsShaderType, IsHairStrandsSupported
#include <HAL/IConsoleManager.h>               // ECVF_SetByCode
#include <MaterialDomain.h>                    // MD_Surface
#include <MaterialSceneTextureId.h>            // ESceneTextureId
#include <MaterialShared.h>                    // FMaterial, FMaterialShaders, FMaterialShaderTypes, IsOpaqueOrMaskedBlendMode, IsTranslucentBlendMode
#include <MaterialTypes.h>                     // FHashedMaterialParameterInfo
#include <Materials/MaterialInstanceDynamic.h> // UMaterialInstanceDynamic
#include <Materials/MaterialInterface.h>       // UMaterialInterface
#include <Materials/MaterialRenderProxy.h>     // FMaterialRenderProxy
#include <Math/IntRect.h>                      // FIntRect
#include <Math/Vector2D.h>                     // FVector2f
#include <Math/Vector4.h>                      // FVector4f
#include <MeshBatch.h>                         // FMeshBatch
#include <MeshMaterialShader.h>                // FMeshMaterialShader, FMeshMaterialShaderElementData, FMeshMaterialShaderPermutationParameters
#include <MeshPassProcessor.h>                 // FMeshPassProcessor, FMeshPassProcessorRenderState, TMeshProcessorShaders
#include <MeshPassProcessor.inl>               // FMeshPassProcessor::BuildMeshDrawCommands
#include <PipelineStateCache.h>                // SetGraphicsPipelineState
#include <PixelFormat.h>                       // PF_X24_G8
#include <PostProcess/PostProcessInputs.h>     // FPostProcessingInputs
#include <PrimitiveSceneInfo.h>                // FPrimitiveSceneInfo
#include <PrimitiveSceneProxy.h>               // FPrimitiveSceneProxy
#include <PrimitiveViewRelevance.h>            // FPrimitiveViewRelevance
#include <RenderGraphBuilder.h>                // FRDGBuilder
#include <RenderGraphDefinitions.h>            // ERDGPassFlags
#include <RenderGraphEvent.h>                  // RDG_EVENT_NAME
#include <RenderGraphResources.h>              // FRDGTextureSRVDesc
#include <RenderGraphUtils.h>                  // AddClearDepthStencilPass, AddClearRenderTargetPass, AddCopyTexturePass, FComputeShaderUtils, HasBeenProduced
#include <RenderingThread.h>                   // ENQUEUE_RENDER_COMMAND
#include <RenderUtils.h>                       // IsUsingDBuffers, Substrate::IsSubstrateEnabled
#include <RHICommandList.h>                    // FRHICommandList, FRHICommandListImmediate
#include <RHIDefinitions.h>                    // CF_Always, CF_DepthNearOrEqual, CW_ALPHA, CW_NONE, CW_RGB, CW_RGBA, EColorWriteMask, ERenderTargetLoadAction, EStencilMask, PT_RectList, PT_TriangleList, SF_Compute, SF_Pixel, SF_Vertex, SO_Keep, SO_Replace
#include <RHIFeatureLevel.h>                   // ERHIFeatureLevel
#include <RHIResources.h>                      // FExclusiveDepthStencil, FGraphicsPipelineStateInitializer, FRHIBlendState, FRHIDepthStencilState
#include <RHIShaderPlatform.h>                 // GMaxRHIShaderPlatform
#include <RHIStaticStates.h>                   // TStaticBlendState, TStaticBlendStateWriteMask, TStaticDepthStencilState, TStaticRasterizerState
#include <SceneInterface.h>
#include <SceneManagement.h>                   // FMeshBatchAndRelevance
#include <SceneRendererInterface.h>            // GetSceneUniformBufferRef
#include <SceneTextures.h>                     // FSceneTextures
#include <SceneUniformBuffer.h>                // FSceneUniformParameters
#include <SceneUtils.h>                        // AAM_None, ECustomDepthMode, GetCustomDepthMode, IsCustomDepthPassEnabled
#include <SceneView.h>                         // EPrimaryScreenPercentageMethod, FSceneView, FViewShaderParameters, FViewUniformShaderParameters
#include <ShaderCore.h>                        // FShaderCompilerEnvironment
#include <ShaderParameterMacros.h>             // BEGIN_SHADER_PARAMETER_STRUCT, FDepthStencilBinding, FRenderTargetBinding, RENDER_TARGET_BINDING_SLOTS, SHADER_PARAMETER_RDG_TEXTURE_UAV, SHADER_PARAMETER_STRUCT_REF
#include <ShaderParameterStruct.h>             // SetShaderParameters, SHADER_USE_PARAMETER_STRUCT
#include <ShaderPermutation.h>                 // SHADER_PERMUTATION_BOOL, TShaderPermutationDomain
#include <ShowFlags.h>                         // FEngineShowFlags
#include <SimpleMeshDrawCommandPass.h>         // AddSimpleMeshPass, FDynamicPassMeshDrawListContext, FInstanceCullingDrawParams
#include <StaticMeshBatch.h>                   // FStaticMeshBatch
#include <UObject/UnrealType.h>                // FPropertyChangedEvent
#include <UObject/UObjectGlobals.h>            // LoadObject
#include <VertexFactory.h>                     // FVertexFactoryType

// private headers need custom include paths in SpModuleRules.Build.cs
#include <HairStrands/HairStrandsData.h> // FHairStrandsTiles, FHairStrandsVisibilityData
#include <ScenePrivate.h>                // FScene
#include <ScenePrivateBase.h>            // FSceneSetBitIterator
#include <SceneRendering.h>              // FViewFamilyInfo, FViewInfo

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/ScopedConsoleVariable.h"
#include "SpCore/SpRendererUtils.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"

//
// Shader compilation helper functions
//

// We compile our shaders for every opaque and masked surface material that uses the hair shading model, except for
// Nanite vertex factories, because Nanite meshes aren't drawn by mesh passes, and the hair strands vertex factory,
// because hair strands aren't rendered in the base pass. We assume the legacy GBuffer layout, see SpCore/Shaders/SpOverwriteGBufferHairNormalsWithVertexNormals.usf.
static bool shouldCompileOverwriteGBufferHairNormalsWithVertexNormalsShader(const FMeshMaterialShaderPermutationParameters& parameters)
{
    return
        !Substrate::IsSubstrateEnabled() &&
        !parameters.VertexFactoryType->SupportsNaniteRendering() &&
        Unreal::toStdString(parameters.VertexFactoryType->GetFName()) != "FHairStrandsVertexFactory" &&
        parameters.MaterialParameters.MaterialDomain == MD_Surface &&
        IsOpaqueOrMaskedBlendMode(parameters.MaterialParameters) &&
        parameters.MaterialParameters.ShadingModels.HasShadingModel(MSM_Hair);
}

// We compile our shaders for every translucent surface material, except for Nanite vertex factories, because Nanite
// doesn't support translucent materials. We assume the legacy GBuffer layout, see SpCore/Shaders/SpResolveTranslucentSurfacesToOpaque.usf.
static bool shouldCompileResolveTranslucentSurfacesToOpaqueShader(const FMeshMaterialShaderPermutationParameters& parameters)
{
    return
        !Substrate::IsSubstrateEnabled() &&
        !parameters.VertexFactoryType->SupportsNaniteRendering() &&
        parameters.MaterialParameters.MaterialDomain == MD_Surface &&
        IsTranslucentBlendMode(parameters.MaterialParameters);
}

//
// Blend state helper functions
//

// TStaticBlendStateWriteMask takes the write mask of each render target as a template argument, so we choose the
// instantiation that matches write_masks at runtime, one render target at a time, i.e., TWriteMasks contains the write
// masks that have already been chosen for the first sizeof...(TWriteMasks) render targets. The remaining render targets
// use CW_RGBA.
template <EColorWriteMask... TWriteMasks>
static FRHIBlendState* getStaticBlendStateWriteMask(const std::array<EColorWriteMask, 4>& write_masks)
{
    constexpr size_t render_target_index = sizeof...(TWriteMasks);
    if constexpr (render_target_index == 4) {
        return TStaticBlendStateWriteMask<TWriteMasks...>::GetRHI();
    } else {
        switch (write_masks.at(render_target_index)) {
            case CW_NONE:  return getStaticBlendStateWriteMask<TWriteMasks..., CW_NONE>(write_masks);
            case CW_ALPHA: return getStaticBlendStateWriteMask<TWriteMasks..., CW_ALPHA>(write_masks);
            case CW_RGBA:  return getStaticBlendStateWriteMask<TWriteMasks..., CW_RGBA>(write_masks);
            default:
                SP_ASSERT(false);
                return nullptr;
        }
    }
}

//
// Depth-stencil state helper functions
//

// Equivalent to GetCustomDepthStencilState(...) in Engine/Source/Runtime/Renderer/Private/CustomDepthRendering.cpp,
// which isn't exported from the Renderer module. Returns the depth-stencil state that Unreal's renderer uses to draw
// into custom depth, i.e., we write depth, and if write_stencil is true, we also write the stencil reference value into
// custom stencil with stencil_write_mask.
static FRHIDepthStencilState* getCustomDepthStencilState(bool write_stencil, EStencilMask stencil_write_mask)
{
    if (!write_stencil) {
        return TStaticDepthStencilState<true, CF_DepthNearOrEqual>::GetRHI();
    }
    switch (stencil_write_mask) {
        case SM_Default: return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Keep,    SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 255>::GetRHI();
        case SM_255:     return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Replace, SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 255>::GetRHI();
        case SM_1:       return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Replace, SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 1>::GetRHI();
        case SM_2:       return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Replace, SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 2>::GetRHI();
        case SM_4:       return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Replace, SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 4>::GetRHI();
        case SM_8:       return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Replace, SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 8>::GetRHI();
        case SM_16:      return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Replace, SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 16>::GetRHI();
        case SM_32:      return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Replace, SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 32>::GetRHI();
        case SM_64:      return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Replace, SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 64>::GetRHI();
        case SM_128:     return TStaticDepthStencilState<true, CF_DepthNearOrEqual, true, CF_Always, SO_Keep, SO_Replace, SO_Replace, false, CF_Always, SO_Keep, SO_Keep, SO_Keep, 255, 128>::GetRHI();
        default:
            SP_ASSERT(false);
            return nullptr;
    }
}

//
// Hair tile rendering
//

bool FSpHairTilePassVS::ShouldCompilePermutation(const FGlobalShaderPermutationParameters& parameters)
{
    return IsHairStrandsSupported(EHairStrandsShaderType::Strands, parameters.Platform);
}

void FSpHairTilePassVS::ModifyCompilationEnvironment(const FGlobalShaderPermutationParameters& parameters, FShaderCompilerEnvironment& environment)
{
    FGlobalShader::ModifyCompilationEnvironment(parameters, environment);
    environment.SetDefine(Unreal::toTCharPtr("SHADER_TILE_VS"), 1);
}
IMPLEMENT_GLOBAL_SHADER(FSpHairTilePassVS, "/Engine/Private/HairStrands/HairStrandsVisibilityTile.usf", "MainVS", SF_Vertex);

//
// SPEAR resolve-to-opaque rendering for hair strands
//

// Adapted from FSpOverwriteSceneColorWithHairStrandProxyIdsPS in SpCore/SpProxyIdRenderer.cpp.
class FSpResolveHairStrandsToOpaquePS : public FGlobalShader
{
public:
    DECLARE_GLOBAL_SHADER(FSpResolveHairStrandsToOpaquePS);
    SHADER_USE_PARAMETER_STRUCT(FSpResolveHairStrandsToOpaquePS, FGlobalShader);

    class FResolveDepth : SHADER_PERMUTATION_BOOL("SP_RESOLVE_HAIR_STRANDS_TO_OPAQUE_DEPTH");
    using FPermutationDomain = TShaderPermutationDomain<FResolveDepth>;

    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_INCLUDE(FSpHairTilePassVS::FParameters, TileData)
        SHADER_PARAMETER(float, SpCoverageThreshold)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float>, CoverageTexture)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D, SpPreHairStrandSceneTexture)
        RENDER_TARGET_BINDING_SLOTS()
    END_SHADER_PARAMETER_STRUCT()

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& parameters)
    {
        return IsHairStrandsSupported(EHairStrandsShaderType::Strands, parameters.Platform);
    }
};
IMPLEMENT_GLOBAL_SHADER(FSpResolveHairStrandsToOpaquePS, "/Plugin/SpCore/SpResolveHairStrandsToOpaque.usf", "MainPS", SF_Pixel);

// Adapted from FSpResolveHairStrandsToOpaquePS.
class FSpDrawHairStrandsIntoCustomDepthPS : public FGlobalShader
{
public:
    DECLARE_GLOBAL_SHADER(FSpDrawHairStrandsIntoCustomDepthPS);
    SHADER_USE_PARAMETER_STRUCT(FSpDrawHairStrandsIntoCustomDepthPS, FGlobalShader);

    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_INCLUDE(FSpHairTilePassVS::FParameters, TileData)
        SHADER_PARAMETER(float, SpCoverageThreshold)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float>, CoverageTexture)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float>, HairOnlyDepthTexture)
        RENDER_TARGET_BINDING_SLOTS()
    END_SHADER_PARAMETER_STRUCT()

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& parameters)
    {
        return IsHairStrandsSupported(EHairStrandsShaderType::Strands, parameters.Platform);
    }
};
IMPLEMENT_GLOBAL_SHADER(FSpDrawHairStrandsIntoCustomDepthPS, "/Plugin/SpCore/SpResolveHairStrandsToOpaque.usf", "MainCustomDepthPS", SF_Pixel);

//
// SPEAR resolve-to-opaque rendering for hair cards and hair meshes
//

class FSpOverwriteGBufferHairNormalsWithVertexNormalsShaderElementData : public FMeshMaterialShaderElementData
{
public:
    float depth_bias_ = 0.0f;
    float slope_scaled_depth_bias_ = 0.0f;
};

// Adapted from FSpResolveTranslucentSurfacesToOpaqueVS.
class FSpOverwriteGBufferHairNormalsWithVertexNormalsVS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpOverwriteGBufferHairNormalsWithVertexNormalsVS, MeshMaterial);
public:
    FSpOverwriteGBufferHairNormalsWithVertexNormalsVS() = default;
    FSpOverwriteGBufferHairNormalsWithVertexNormalsVS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer) {}

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileOverwriteGBufferHairNormalsWithVertexNormalsShader(parameters);
    }
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpOverwriteGBufferHairNormalsWithVertexNormalsVS, TEXT("/Plugin/SpCore/SpOverwriteGBufferHairNormalsWithVertexNormals.usf"), TEXT("MainVS"), SF_Vertex);

// Adapted from FSpResolveTranslucentSurfacesToOpaquePS.
class FSpOverwriteGBufferHairNormalsWithVertexNormalsPS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpOverwriteGBufferHairNormalsWithVertexNormalsPS, MeshMaterial);
public:
    FSpOverwriteGBufferHairNormalsWithVertexNormalsPS() = default;
    FSpOverwriteGBufferHairNormalsWithVertexNormalsPS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer)
    {
        // SPF_Optional because the shader compiler can remove our parameters from materials that discard every pixel,
        // see FSpResolveTranslucentSurfacesToOpaquePS::FSpResolveTranslucentSurfacesToOpaquePS(...).
        SpDepthBias.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpDepthBias"), SPF_Optional);
        SpSlopeScaledDepthBias.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpSlopeScaledDepthBias"), SPF_Optional);
    }

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileOverwriteGBufferHairNormalsWithVertexNormalsShader(parameters);
    }

    void GetShaderBindings(
        const FScene* scene,
        ERHIFeatureLevel::Type feature_level,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        const FSpOverwriteGBufferHairNormalsWithVertexNormalsShaderElementData& shader_element_data,
        FMeshDrawSingleShaderBindings& shader_bindings) const
    {
        FMeshMaterialShader::GetShaderBindings(scene, feature_level, primitive_scene_proxy, material_render_proxy, material, shader_element_data, shader_bindings);
        shader_bindings.Add(SpDepthBias, shader_element_data.depth_bias_);
        shader_bindings.Add(SpSlopeScaledDepthBias, shader_element_data.slope_scaled_depth_bias_);
    }

    LAYOUT_FIELD(FShaderParameter, SpDepthBias);
    LAYOUT_FIELD(FShaderParameter, SpSlopeScaledDepthBias);
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpOverwriteGBufferHairNormalsWithVertexNormalsPS, TEXT("/Plugin/SpCore/SpOverwriteGBufferHairNormalsWithVertexNormals.usf"), TEXT("MainPS"), SF_Pixel);

// Adapted from FSpResolveTranslucentSurfacesToOpaqueMeshProcessor.
class FSpOverwriteGBufferHairNormalsWithVertexNormalsMeshProcessor : public FMeshPassProcessor
{
public:
    FSpOverwriteGBufferHairNormalsWithVertexNormalsMeshProcessor(
        const FScene* scene,
        const FSceneView* view,
        FMeshPassDrawListContext* draw_list_context,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
        : FMeshPassProcessor(EMeshPass::Num, scene, view->GetFeatureLevel(), view, draw_list_context)
    {
        depth_bias_ = sp_resolve_to_opaque_render_state.render_settings_.DepthBias;
        slope_scaled_depth_bias_ = sp_resolve_to_opaque_render_state.render_settings_.SlopeScaledDepthBias;

        // We only overwrite the stored normal in GBufferA.rgb, and we keep the per-object data that the base pass stored
        // in GBufferA.a. We don't write depth, and we only draw where our depth matches the depth that the base pass
        // wrote, so we only draw the hair surfaces that are visible in the GBuffer.
        render_state_.SetBlendState(TStaticBlendState<CW_RGB>::GetRHI());
        render_state_.SetDepthStencilState(TStaticDepthStencilState<false, CF_DepthNearOrEqual>::GetRHI());
    }

    // Walk the material's fallback chain until we find a material whose shaders are available, see FSpResolveTranslucentSurfacesToOpaqueMeshProcessor::AddMeshBatch(...).
    // If a material falls back to a material that isn't opaque or masked, or doesn't use the hair shading model, e.g.,
    // the default surface material while its shaders are compiling, then the base pass draws it with that material too,
    // so there is nothing for us to draw.
    void AddMeshBatch(const FMeshBatch& RESTRICT mesh_batch, uint64 batch_element_mask, const FPrimitiveSceneProxy* RESTRICT primitive_scene_proxy, int32 static_mesh_id = -1) override
    {
        SP_ASSERT(primitive_scene_proxy);

        const FMaterialRenderProxy* material_render_proxy = mesh_batch.MaterialRenderProxy;
        while (material_render_proxy) {
            const FMaterial* material = material_render_proxy->GetMaterialNoFallback(FeatureLevel);
            if (material && material->GetRenderingThreadShaderMap()) {
                if (!IsOpaqueOrMaskedBlendMode(*material) || !material->GetShadingModels().HasShadingModel(MSM_Hair)) {
                    return;
                }
                bool added = tryAddMeshBatch(mesh_batch, batch_element_mask, primitive_scene_proxy, static_mesh_id, *material_render_proxy, *material);
                if (added) {
                    return;
                }
            }
            material_render_proxy = material_render_proxy->GetFallback(FeatureLevel);
        }
        SP_ASSERT(false);
    }

private:
    bool tryAddMeshBatch(
        const FMeshBatch& mesh_batch,
        uint64 batch_element_mask,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        int32 static_mesh_id,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material)
    {
        SP_ASSERT(mesh_batch.VertexFactory);

        FMaterialShaderTypes shader_types;
        shader_types.AddShaderType<FSpOverwriteGBufferHairNormalsWithVertexNormalsVS>();
        shader_types.AddShaderType<FSpOverwriteGBufferHairNormalsWithVertexNormalsPS>();
        FMaterialShaders shaders;
        if (!material.TryGetShaders(shader_types, mesh_batch.VertexFactory->GetType(), shaders)) {
            return false;
        }

        TMeshProcessorShaders<FSpOverwriteGBufferHairNormalsWithVertexNormalsVS, FSpOverwriteGBufferHairNormalsWithVertexNormalsPS> pass_shaders;
        shaders.TryGetVertexShader(pass_shaders.VertexShader);
        shaders.TryGetPixelShader(pass_shaders.PixelShader);

        FSpOverwriteGBufferHairNormalsWithVertexNormalsShaderElementData shader_element_data;
        shader_element_data.InitializeMeshMaterialData(ViewIfDynamicMeshCommand, primitive_scene_proxy, mesh_batch, static_mesh_id, false);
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

    float depth_bias_ = 0.0f;
    float slope_scaled_depth_bias_ = 0.0f;
    FMeshPassProcessorRenderState render_state_;
};

//
// SPEAR resolve-to-opaque rendering for translucent surfaces
//

class FSpResolveTranslucentSurfacesToOpaqueShaderElementData : public FMeshMaterialShaderElementData
{
public:
    float opacity_threshold_ = 0.0f;
    FVector4f scene_color_ = FVector4f::Zero();
    uint32 shading_model_ = 0;
};

// Shared by FSpResolveTranslucentSurfacesToOpaqueVS and FSpResolveTranslucentSurfacesToOpaquePS, because our vertex
// shader outputs the previous position that our pixel shader reads to compute velocity.
class FSpWriteVelocity : SHADER_PERMUTATION_BOOL("SP_WRITE_VELOCITY");

// Adapted from FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS in SpCore/SpProxyIdRenderer.cpp.
class FSpResolveTranslucentSurfacesToOpaqueVS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpResolveTranslucentSurfacesToOpaqueVS, MeshMaterial);
public:
    using FPermutationDomain = TShaderPermutationDomain<FSpWriteVelocity>;

    FSpResolveTranslucentSurfacesToOpaqueVS() = default;
    FSpResolveTranslucentSurfacesToOpaqueVS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer) {}

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileResolveTranslucentSurfacesToOpaqueShader(parameters);
    }
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpResolveTranslucentSurfacesToOpaqueVS, TEXT("/Plugin/SpCore/SpResolveTranslucentSurfacesToOpaque.usf"), TEXT("MainVS"), SF_Vertex);

// Adapted from FSpOverwriteSceneColorWithMeshProxyIdsPS in SpCore/SpProxyIdRenderer.cpp.
class FSpResolveTranslucentSurfacesToOpaquePS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpResolveTranslucentSurfacesToOpaquePS, MeshMaterial);
public:
    class FOverwriteSceneColor : SHADER_PERMUTATION_BOOL("SP_OVERWRITE_SCENE_COLOR");
    class FOverwriteShadingModel : SHADER_PERMUTATION_BOOL("SP_OVERWRITE_SHADING_MODEL");
    class FOverwriteHairNormalsWithVertexNormals : SHADER_PERMUTATION_BOOL("SP_OVERWRITE_HAIR_NORMALS_WITH_VERTEX_NORMALS");
    using FPermutationDomain = TShaderPermutationDomain<FOverwriteSceneColor, FOverwriteShadingModel, FOverwriteHairNormalsWithVertexNormals, FSpWriteVelocity>;

    FSpResolveTranslucentSurfacesToOpaquePS() = default;
    FSpResolveTranslucentSurfacesToOpaquePS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer)
    {
        // SPF_Optional because the shader compiler can remove our parameters from materials that discard every pixel,
        // and from permutations that don't use them, see FSpOverwriteSceneColorWithMeshProxyIdsPS::FSpOverwriteSceneColorWithMeshProxyIdsPS(...)
        // in SpCore/SpProxyIdRenderer.cpp.
        SpOpacityThreshold.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpOpacityThreshold"), SPF_Optional);
        SpSceneColor.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpSceneColor"), SPF_Optional);
        SpShadingModel.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpShadingModel"), SPF_Optional);
    }

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileResolveTranslucentSurfacesToOpaqueShader(parameters);
    }

    void GetShaderBindings(
        const FScene* scene,
        ERHIFeatureLevel::Type feature_level,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        const FSpResolveTranslucentSurfacesToOpaqueShaderElementData& shader_element_data,
        FMeshDrawSingleShaderBindings& shader_bindings) const
    {
        FMeshMaterialShader::GetShaderBindings(scene, feature_level, primitive_scene_proxy, material_render_proxy, material, shader_element_data, shader_bindings);
        shader_bindings.Add(SpOpacityThreshold, shader_element_data.opacity_threshold_);
        shader_bindings.Add(SpSceneColor, shader_element_data.scene_color_);
        shader_bindings.Add(SpShadingModel, shader_element_data.shading_model_);
    }

    LAYOUT_FIELD(FShaderParameter, SpOpacityThreshold);
    LAYOUT_FIELD(FShaderParameter, SpSceneColor);
    LAYOUT_FIELD(FShaderParameter, SpShadingModel);
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpResolveTranslucentSurfacesToOpaquePS, TEXT("/Plugin/SpCore/SpResolveTranslucentSurfacesToOpaque.usf"), TEXT("MainPS"), SF_Pixel);

// Adapted from FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor in SpCore/SpProxyIdRenderer.cpp.
class FSpResolveTranslucentSurfacesToOpaqueMeshProcessor : public FMeshPassProcessor
{
public:
    FSpResolveTranslucentSurfacesToOpaqueMeshProcessor(
        const FScene* scene,
        const FSceneView* view,
        FMeshPassDrawListContext* draw_list_context,
        FRHIBlendState* blend_state,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
        : FMeshPassProcessor(EMeshPass::Num, scene, view->GetFeatureLevel(), view, draw_list_context)
    {
        SP_ASSERT(blend_state);

        hair_opacity_threshold_ = sp_resolve_to_opaque_render_state.render_settings_.HairOpacityThreshold;
        translucent_opacity_threshold_ = sp_resolve_to_opaque_render_state.render_settings_.TranslucentOpacityThreshold;
        scene_color_ = FVector4f(sp_resolve_to_opaque_render_state.scene_color_);
        shading_model_ = sp_resolve_to_opaque_render_state.shading_model_;

        permutation_vector_.Set<FSpResolveTranslucentSurfacesToOpaquePS::FOverwriteSceneColor>(sp_resolve_to_opaque_render_state.overwrite_scene_color_);
        permutation_vector_.Set<FSpResolveTranslucentSurfacesToOpaquePS::FOverwriteShadingModel>(sp_resolve_to_opaque_render_state.overwrite_shading_model_);
        permutation_vector_.Set<FSpResolveTranslucentSurfacesToOpaquePS::FOverwriteHairNormalsWithVertexNormals>(sp_resolve_to_opaque_render_state.overwrite_hair_normals_with_vertex_normals_);

        bool write_velocity = sp_resolve_to_opaque_render_state.output_buffers_.contains(SpResolveToOpaqueBufferId::Velocity);
        vs_permutation_vector_.Set<FSpWriteVelocity>(write_velocity);
        permutation_vector_.Set<FSpWriteVelocity>(write_velocity);

        // We write depth, so overlapping translucent surfaces are resolved in depth order, and translucent surfaces
        // behind opaque surfaces fail the depth test.
        render_state_.SetBlendState(blend_state);
        render_state_.SetDepthStencilState(TStaticDepthStencilState<true, CF_DepthNearOrEqual>::GetRHI());
    }

    // Walk the material's fallback chain until we find a material whose shaders are available. If a material falls
    // back to a material that isn't translucent, e.g., the default surface material while its shaders are compiling,
    // then Unreal's renderer draws it as opaque in its base pass, so there is nothing for us to draw.
    void AddMeshBatch(const FMeshBatch& RESTRICT mesh_batch, uint64 batch_element_mask, const FPrimitiveSceneProxy* RESTRICT primitive_scene_proxy, int32 static_mesh_id = -1) override
    {
        SP_ASSERT(primitive_scene_proxy);

        const FMaterialRenderProxy* material_render_proxy = mesh_batch.MaterialRenderProxy;
        while (material_render_proxy) {
            const FMaterial* material = material_render_proxy->GetMaterialNoFallback(FeatureLevel);
            if (material && material->GetRenderingThreadShaderMap()) {
                if (!IsTranslucentBlendMode(*material)) {
                    return;
                }
                bool added = tryAddMeshBatch(mesh_batch, batch_element_mask, primitive_scene_proxy, static_mesh_id, *material_render_proxy, *material);
                if (added) {
                    return;
                }
            }
            material_render_proxy = material_render_proxy->GetFallback(FeatureLevel);
        }
        SP_ASSERT(false);
    }

private:
    bool tryAddMeshBatch(
        const FMeshBatch& mesh_batch,
        uint64 batch_element_mask,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        int32 static_mesh_id,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material)
    {
        SP_ASSERT(mesh_batch.VertexFactory);

        FMaterialShaderTypes shader_types;
        shader_types.AddShaderType<FSpResolveTranslucentSurfacesToOpaqueVS>(vs_permutation_vector_.ToDimensionValueId());
        shader_types.AddShaderType<FSpResolveTranslucentSurfacesToOpaquePS>(permutation_vector_.ToDimensionValueId());
        FMaterialShaders shaders;
        if (!material.TryGetShaders(shader_types, mesh_batch.VertexFactory->GetType(), shaders)) {
            return false;
        }

        TMeshProcessorShaders<FSpResolveTranslucentSurfacesToOpaqueVS, FSpResolveTranslucentSurfacesToOpaquePS> pass_shaders;
        shaders.TryGetVertexShader(pass_shaders.VertexShader);
        shaders.TryGetPixelShader(pass_shaders.PixelShader);

        // Hair cards and hair meshes use the hair opacity threshold, see FSpResolveToOpaqueRenderSettingsBase::HairOpacityThreshold.
        FSpResolveTranslucentSurfacesToOpaqueShaderElementData shader_element_data;
        shader_element_data.InitializeMeshMaterialData(ViewIfDynamicMeshCommand, primitive_scene_proxy, mesh_batch, static_mesh_id, false);
        if (SpResolveToOpaqueRenderer::isHairCardsVertexFactoryType(mesh_batch.VertexFactory->GetType())) {
            shader_element_data.opacity_threshold_ = hair_opacity_threshold_;
        } else {
            shader_element_data.opacity_threshold_ = translucent_opacity_threshold_;
        }
        shader_element_data.scene_color_ = scene_color_;
        shader_element_data.shading_model_ = shading_model_;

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

    float hair_opacity_threshold_ = 0.0f;
    float translucent_opacity_threshold_ = 0.0f;
    FVector4f scene_color_ = FVector4f::Zero();
    uint32 shading_model_ = 0;
    FSpResolveTranslucentSurfacesToOpaqueVS::FPermutationDomain vs_permutation_vector_;
    FSpResolveTranslucentSurfacesToOpaquePS::FPermutationDomain permutation_vector_;
    FMeshPassProcessorRenderState render_state_;
};

class FSpDrawTranslucentSurfacesIntoCustomDepthShaderElementData : public FMeshMaterialShaderElementData
{
public:
    float opacity_threshold_ = 0.0f;
};

// Adapted from FSpResolveTranslucentSurfacesToOpaquePS.
class FSpDrawTranslucentSurfacesIntoCustomDepthPS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpDrawTranslucentSurfacesIntoCustomDepthPS, MeshMaterial);
public:
    FSpDrawTranslucentSurfacesIntoCustomDepthPS() = default;
    FSpDrawTranslucentSurfacesIntoCustomDepthPS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer)
    {
        // SPF_Optional because the shader compiler can remove our parameters from materials that discard every pixel,
        // see FSpResolveTranslucentSurfacesToOpaquePS::FSpResolveTranslucentSurfacesToOpaquePS(...).
        SpOpacityThreshold.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpOpacityThreshold"), SPF_Optional);
    }

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileResolveTranslucentSurfacesToOpaqueShader(parameters);
    }

    void GetShaderBindings(
        const FScene* scene,
        ERHIFeatureLevel::Type feature_level,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        const FSpDrawTranslucentSurfacesIntoCustomDepthShaderElementData& shader_element_data,
        FMeshDrawSingleShaderBindings& shader_bindings) const
    {
        FMeshMaterialShader::GetShaderBindings(scene, feature_level, primitive_scene_proxy, material_render_proxy, material, shader_element_data, shader_bindings);
        shader_bindings.Add(SpOpacityThreshold, shader_element_data.opacity_threshold_);
    }

    LAYOUT_FIELD(FShaderParameter, SpOpacityThreshold);
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpDrawTranslucentSurfacesIntoCustomDepthPS, TEXT("/Plugin/SpCore/SpResolveTranslucentSurfacesToOpaque.usf"), TEXT("MainCustomDepthPS"), SF_Pixel);

// Adapted from FSpResolveTranslucentSurfacesToOpaqueMeshProcessor, and from FCustomDepthPassMeshProcessor in
// Engine/Source/Runtime/Renderer/Private/CustomDepthRendering.cpp.
class FSpDrawTranslucentSurfacesIntoCustomDepthMeshProcessor : public FMeshPassProcessor
{
public:
    FSpDrawTranslucentSurfacesIntoCustomDepthMeshProcessor(
        const FScene* scene,
        const FSceneView* view,
        FMeshPassDrawListContext* draw_list_context,
        const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
        : FMeshPassProcessor(EMeshPass::Num, scene, view->GetFeatureLevel(), view, draw_list_context)
    {
        hair_opacity_threshold_ = sp_resolve_to_opaque_render_state.render_settings_.HairOpacityThreshold;
        translucent_opacity_threshold_ = sp_resolve_to_opaque_render_state.render_settings_.TranslucentOpacityThreshold;
        force_allow_custom_depth_writes_ = sp_resolve_to_opaque_render_state.render_settings_.bForceAllowCustomDepthWrites;
        write_stencil_ = GetCustomDepthMode() == ECustomDepthMode::EnabledWithStencil;

        // Our pixel shader only writes depth, i.e., we don't bind any render targets, and our depth-stencil state
        // depends on each primitive's custom stencil write mask, so we set it in tryAddMeshBatch(...).
        vs_permutation_vector_.Set<FSpWriteVelocity>(false);
        render_state_.SetBlendState(TStaticBlendState<CW_NONE>::GetRHI());
    }

    // Walk the material's fallback chain until we find a material whose shaders are available, see FSpResolveTranslucentSurfacesToOpaqueMeshProcessor::AddMeshBatch(...).
    // Like Unreal's renderer, we only draw primitives that render custom depth, but we also draw translucent surfaces
    // whose material doesn't allow custom depth writes if bForceAllowCustomDepthWrites is set.
    void AddMeshBatch(const FMeshBatch& RESTRICT mesh_batch, uint64 batch_element_mask, const FPrimitiveSceneProxy* RESTRICT primitive_scene_proxy, int32 static_mesh_id = -1) override
    {
        SP_ASSERT(primitive_scene_proxy);

        if (!primitive_scene_proxy->ShouldRenderCustomDepth()) {
            return;
        }

        const FMaterialRenderProxy* material_render_proxy = mesh_batch.MaterialRenderProxy;
        while (material_render_proxy) {
            const FMaterial* material = material_render_proxy->GetMaterialNoFallback(FeatureLevel);
            if (material && material->GetRenderingThreadShaderMap()) {
                if (!IsTranslucentBlendMode(*material) || !(force_allow_custom_depth_writes_ || material->IsTranslucencyWritingCustomDepth())) {
                    return;
                }
                bool added = tryAddMeshBatch(mesh_batch, batch_element_mask, primitive_scene_proxy, static_mesh_id, *material_render_proxy, *material);
                if (added) {
                    return;
                }
            }
            material_render_proxy = material_render_proxy->GetFallback(FeatureLevel);
        }
        SP_ASSERT(false);
    }

private:
    bool tryAddMeshBatch(
        const FMeshBatch& mesh_batch,
        uint64 batch_element_mask,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        int32 static_mesh_id,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material)
    {
        SP_ASSERT(mesh_batch.VertexFactory);

        FMaterialShaderTypes shader_types;
        shader_types.AddShaderType<FSpResolveTranslucentSurfacesToOpaqueVS>(vs_permutation_vector_.ToDimensionValueId());
        shader_types.AddShaderType<FSpDrawTranslucentSurfacesIntoCustomDepthPS>();
        FMaterialShaders shaders;
        if (!material.TryGetShaders(shader_types, mesh_batch.VertexFactory->GetType(), shaders)) {
            return false;
        }

        TMeshProcessorShaders<FSpResolveTranslucentSurfacesToOpaqueVS, FSpDrawTranslucentSurfacesIntoCustomDepthPS> pass_shaders;
        shaders.TryGetVertexShader(pass_shaders.VertexShader);
        shaders.TryGetPixelShader(pass_shaders.PixelShader);

        // Hair cards and hair meshes use the hair opacity threshold, see FSpResolveTranslucentSurfacesToOpaqueMeshProcessor::tryAddMeshBatch(...).
        FSpDrawTranslucentSurfacesIntoCustomDepthShaderElementData shader_element_data;
        shader_element_data.InitializeMeshMaterialData(ViewIfDynamicMeshCommand, primitive_scene_proxy, mesh_batch, static_mesh_id, false);
        if (SpResolveToOpaqueRenderer::isHairCardsVertexFactoryType(mesh_batch.VertexFactory->GetType())) {
            shader_element_data.opacity_threshold_ = hair_opacity_threshold_;
        } else {
            shader_element_data.opacity_threshold_ = translucent_opacity_threshold_;
        }

        // We write each primitive's custom stencil value with its custom stencil write mask, like Unreal's renderer,
        // see FCustomDepthPassMeshProcessor::Process(...) in Engine/Source/Runtime/Renderer/Private/CustomDepthRendering.cpp.
        FMeshPassProcessorRenderState render_state = render_state_;
        render_state.SetDepthStencilState(getCustomDepthStencilState(write_stencil_, primitive_scene_proxy->GetStencilWriteMask()));
        if (write_stencil_) {
            render_state.SetStencilRef(primitive_scene_proxy->GetCustomDepthStencilValue());
        }

        const FMeshDrawingPolicyOverrideSettings override_settings = ComputeMeshOverrideSettings(mesh_batch);
        BuildMeshDrawCommands(
            mesh_batch,
            batch_element_mask,
            primitive_scene_proxy,
            material_render_proxy,
            material,
            render_state,
            pass_shaders,
            ComputeMeshFillMode(material, override_settings),
            ComputeMeshCullMode(material, override_settings),
            CalculateMeshStaticSortKey(pass_shaders.VertexShader, pass_shaders.PixelShader),
            EMeshPassFeatures::Default,
            shader_element_data);

        return true;
    }

    float hair_opacity_threshold_ = 0.0f;
    float translucent_opacity_threshold_ = 0.0f;
    bool force_allow_custom_depth_writes_ = false;
    bool write_stencil_ = false;
    FSpResolveTranslucentSurfacesToOpaqueVS::FPermutationDomain vs_permutation_vector_;
    FMeshPassProcessorRenderState render_state_;
};

//
// SPEAR camera motion velocity
//

class FSpWriteMissingVelocityWithCameraMotionCS : public FGlobalShader
{
public:
    DECLARE_GLOBAL_SHADER(FSpWriteMissingVelocityWithCameraMotionCS);
    SHADER_USE_PARAMETER_STRUCT(FSpWriteMissingVelocityWithCameraMotionCS, FGlobalShader);

    static constexpr int ThreadGroupSize = 8;

    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_REF(FViewUniformShaderParameters, View)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float>, SceneDepthTexture)
        SHADER_PARAMETER_RDG_TEXTURE_UAV(RWTexture2D<float4>, RWVelocityTexture)
    END_SHADER_PARAMETER_STRUCT()

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& parameters)
    {
        return IsFeatureLevelSupported(parameters.Platform, ERHIFeatureLevel::SM5);
    }

    static void ModifyCompilationEnvironment(const FGlobalShaderPermutationParameters& parameters, FShaderCompilerEnvironment& environment)
    {
        FGlobalShader::ModifyCompilationEnvironment(parameters, environment);
        environment.SetDefine(Unreal::toTCharPtr("SP_THREAD_GROUP_SIZE"), ThreadGroupSize);
    }
};
IMPLEMENT_GLOBAL_SHADER(FSpWriteMissingVelocityWithCameraMotionCS, "/Plugin/SpCore/SpWriteMissingVelocityWithCameraMotion.usf", "MainCS", SF_Compute);

//
// SpResolveToOpaqueRenderer
//

std::set<SpResolveToOpaqueBufferId> SpResolveToOpaqueRenderer::getOutputBuffers(const std::set<ESceneTextureId>& scene_textures, const FSpResolveToOpaqueRenderSettings& sp_resolve_to_opaque_render_settings)
{
    SP_ASSERT(IsInGameThread());

    // We assume the legacy GBuffer layout, see SpCore/Shaders/SpResolveTranslucentSurfacesToOpaque.usf.
    SP_ASSERT(!Substrate::IsSubstrateEnabled());

    // Each scene texture reads from the GBuffer textures that its data is stored in, see GetSceneTextureValue(...) and
    // GetGBufferDataUint(...) in Engine/Shaders/Private/DeferredShadingCommon.ush. Velocity is stored in the velocity
    // texture, and custom depth and custom stencil are both stored in the custom depth texture, which Unreal's renderer
    // only creates if r.CustomDepth is at least 1, and only writes custom stencil into if r.CustomDepth is 3. We don't
    // support scene textures that aren't stored in scene depth, GBufferA-D, the velocity texture, or the custom depth
    // texture yet, or scene textures that don't describe a single surface per pixel (e.g., AmbientOcclusion). Post-process
    // inputs (e.g., scene color) aren't resolved, so post-process materials read them unchanged. Scene depth is always
    // resolved, so translucent surfaces are resolved in depth order.
    std::set<SpResolveToOpaqueBufferId> sp_resolve_to_opaque_output_buffers = {SpResolveToOpaqueBufferId::SceneDepth};
    for (auto scene_texture : scene_textures) {
        switch (scene_texture) {
            case PPI_SceneDepth:
            case PPI_PostProcessInput0:
            case PPI_PostProcessInput1:
            case PPI_PostProcessInput2:
            case PPI_PostProcessInput3:
            case PPI_PostProcessInput4:
            case PPI_PostProcessInput5:
            case PPI_PostProcessInput6:
                break;
            case PPI_WorldNormal:
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::GBufferA);
                break;
            case PPI_Metallic:
            case PPI_Specular:
            case PPI_StoredSpecular:
            case PPI_Roughness:
            case PPI_ShadingModelID:
            case PPI_ShadingModelColor:
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::GBufferB);
                break;
            case PPI_StoredBaseColor:
            case PPI_MaterialAO:
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::GBufferC);
                break;
            case PPI_BaseColor:
            case PPI_DiffuseColor:
            case PPI_SpecularColor:
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::GBufferB);
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::GBufferC);
                break;
            case PPI_SubsurfaceColor:
            case PPI_Opacity:
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::GBufferB);
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::GBufferD);
                break;
            case PPI_Velocity:
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::Velocity);
                break;
            case PPI_CustomDepth:
                SP_ASSERT(IsCustomDepthPassEnabled());
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::CustomDepth);
                break;
            case PPI_CustomStencil:
                SP_ASSERT(GetCustomDepthMode() == ECustomDepthMode::EnabledWithStencil);
                sp_resolve_to_opaque_output_buffers.insert(SpResolveToOpaqueBufferId::CustomDepth);
                break;
            default:
                SP_ASSERT(false);
        }
    }

    // If SPEAR rendering is enabled and the coverage threshold is greater than 0, the hair strand pixels whose
    // coverage is at or above the threshold keep the GBuffer data that Unreal's renderer composited into them, so it
    // must write hair GBuffer data into every GBuffer texture that we resolve. If r.HairStrands.WriteGBufferData is 1
    // or 2, Unreal's renderer only writes GBufferA and GBufferB, and if it is 3, it writes every GBuffer texture, see
    // InternalRenderHairComposition(...) in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsComposition.cpp.
    // Our copies of the GBuffer are made after the base pass, so GBuffer decals must be drawn in the base pass, i.e.,
    // DBuffer decals must be enabled, see storePreHairStrandBuffers_RenderThread(...). Our copy of the velocity texture
    // is also made after the base pass, so velocity must be written before or during the base pass, i.e.,
    // r.VelocityOutputPass must be 0 or 1, because if it is 2, Unreal's renderer writes velocity after the hair base
    // pass (see FDeferredShadingSceneRenderer::Render(...) in Engine/Source/Runtime/Renderer/Private/DeferredShadingRenderer.cpp).
    if (sp_resolve_to_opaque_render_settings.HairCoverageThreshold > 0.0f) {
        int write_gbuffer_data = Unreal::getConsoleVariableValueAsInt("r.HairStrands.WriteGBufferData");
        bool gbuffer_a = sp_resolve_to_opaque_output_buffers.contains(SpResolveToOpaqueBufferId::GBufferA);
        bool gbuffer_b = sp_resolve_to_opaque_output_buffers.contains(SpResolveToOpaqueBufferId::GBufferB);
        bool gbuffer_c = sp_resolve_to_opaque_output_buffers.contains(SpResolveToOpaqueBufferId::GBufferC);
        bool gbuffer_d = sp_resolve_to_opaque_output_buffers.contains(SpResolveToOpaqueBufferId::GBufferD);
        if (gbuffer_a || gbuffer_b) {
            SP_ASSERT(write_gbuffer_data >= 1);
        }
        if (gbuffer_c || gbuffer_d) {
            SP_ASSERT(write_gbuffer_data == 3);
        }
        if (gbuffer_a || gbuffer_b || gbuffer_c || gbuffer_d) {
            SP_ASSERT(IsUsingDBuffers(GMaxRHIShaderPlatform));
        }
        if (sp_resolve_to_opaque_output_buffers.contains(SpResolveToOpaqueBufferId::Velocity)) {
            SP_ASSERT(Unreal::getConsoleVariableValueAsInt("r.VelocityOutputPass") != 2);
        }
    }

    return sp_resolve_to_opaque_output_buffers;
}

void SpResolveToOpaqueRenderer::updateSpResolveToOpaqueRenderState_RenderThread(
    FRHICommandListBase& rhi_command_list,
    SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state,
    const FSpResolveToOpaqueRenderSettings& sp_resolve_to_opaque_render_settings,
    const std::set<SpResolveToOpaqueBufferId>& sp_resolve_to_opaque_output_buffers)
{
    sp_resolve_to_opaque_render_state.render_settings_ = sp_resolve_to_opaque_render_settings;
    sp_resolve_to_opaque_render_state.output_buffers_ = sp_resolve_to_opaque_output_buffers;
}

void SpResolveToOpaqueRenderer::postRenderBasePassDeferred_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    clearUnproducedOutputBuffers_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);
    storePreHairStrandBuffers_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);
}

void SpResolveToOpaqueRenderer::prePostProcessPass_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FPostProcessingInputs& inputs,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    // Unreal's renderer draws translucent surfaces after hair strands, so we resolve them in the same order. We
    // overwrite hair normals before resolving translucent surfaces, so we don't overwrite the normals of translucent
    // surfaces in front of hair cards and hair meshes. We draw hair strands into custom depth after resolving them, so
    // we only draw the hair strands that we keep. We write camera motion velocity last, so it is only written into the
    // pixels that don't contain a velocity after every other pass, and it uses the resolved scene depth.
    resolveHairStrandsToOpaque_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);
    drawHairStrandsIntoCustomDepth_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);
    overwriteGBufferHairNormalsWithVertexNormals_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);
    resolveTranslucentSurfacesToOpaque_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);
    drawTranslucentSurfacesIntoCustomDepth_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);
    writeMissingVelocityWithCameraMotion_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);
}

bool SpResolveToOpaqueRenderer::isHairCardsVertexFactoryType(const FVertexFactoryType* vertex_factory_type)
{
    SP_ASSERT(vertex_factory_type);
    return Unreal::toStdString(vertex_factory_type->GetFName()) == "FHairCardsVertexFactory";
}

bool SpResolveToOpaqueRenderer::hasHairStrands_RenderThread(const FSceneView& view)
{
    // HairStrandsMeshElements is only available on FViewInfo, which is a renderer-private type. HairStrandsMeshElements
    // contains the hair strands that are visible in view. Unreal's renderer can compute hair strands visibility even if
    // HairStrandsMeshElements is empty, e.g., for hair strands that are only visible in shadow views (see FHairStrandsMacroGroupData
    // and CreateHairStrandsMacroGroups(...) in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsMacroGroup.cpp),
    // but in this case, there are no hair strands pixels in view.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);
    return !view_info.HairStrandsMeshElements.IsEmpty();
}

FSpMeshPassParameters* SpResolveToOpaqueRenderer::createMeshPassParameters_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view)
{
    // The view uniform buffers are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    FSpMeshPassParameters* parameters = graph_builder.AllocParameters<FSpMeshPassParameters>();
    parameters->View.View          = view_info.ViewUniformBuffer;
    parameters->View.InstancedView = view_info.GetInstancedViewUniformBuffer();
    parameters->Scene              = GetSceneUniformBufferRef(graph_builder, view_info);
    SP_ASSERT(parameters->Scene);

    return parameters;
}

void SpResolveToOpaqueRenderer::addMainPassMeshBatches_RenderThread(
    const FSceneView& view,
    FMeshPassProcessor& mesh_processor,
    const std::function<bool(int32_t primitive_index)>& should_add_primitive)
{
    // The visibility maps and dynamic mesh elements are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    SP_ASSERT(view_info.Family);
    SP_ASSERT(view_info.Family->Scene);

    const FScene* scene = view_info.Family->Scene->GetRenderScene();
    SP_ASSERT(scene);

    for (FSceneSetBitIterator itr(view_info.PrimitiveVisibilityMap); itr; ++itr) {
        int32_t primitive_index = itr.GetIndex();
        if (!should_add_primitive(primitive_index)) {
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

    for (auto& mesh_batch_and_relevance : view_info.DynamicMeshElements) {
        SP_ASSERT(mesh_batch_and_relevance.Mesh);
        if (mesh_batch_and_relevance.Mesh->bUseForMaterial && mesh_batch_and_relevance.GetRenderInMainPass()) {
            mesh_processor.AddMeshBatch(*mesh_batch_and_relevance.Mesh, ~0ull, mesh_batch_and_relevance.PrimitiveSceneProxy);
        }
    }
}

void SpResolveToOpaqueRenderer::storePreHairStrandBuffers_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    // Unreal's renderer composites hair into scene depth and the GBuffer after lighting and before post-processing (see
    // InternalRenderHairComposition(...) in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsComposition.cpp),
    // so we copy them here, and resolveHairStrandsToOpaque_RenderThread(...) uses our copies for hair pixels whose
    // coverage is below the threshold. We only need our copies if the view contains hair strands.
    if (sp_resolve_to_opaque_render_state.render_settings_.HairCoverageThreshold == 0.0f || !hasHairStrands_RenderThread(view)) {
        return;
    }

    // We assume the legacy GBuffer layout, see getOutputBuffers(...).
    SP_ASSERT(!Substrate::IsSubstrateEnabled());

    for (auto sp_resolve_to_opaque_buffer_id : sp_resolve_to_opaque_render_state.output_buffers_) {
        if (!isPreHairStrandBuffer(sp_resolve_to_opaque_buffer_id)) {
            continue;
        }
        storePreHairStrandBuffer_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state, sp_resolve_to_opaque_buffer_id);
    }
}

void SpResolveToOpaqueRenderer::storePreHairStrandBuffer_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state,
    SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id)
{
    std::map<const FSceneView*, std::map<SpResolveToOpaqueBufferId, FRDGTextureRef>>& pre_hair_strand_buffers =
        sp_resolve_to_opaque_render_state.pre_hair_strand_buffers_;

    // Our copies belong to graph_builder, so they must not be used after graph_builder executes. We remove all of the
    // copies for view when graph_builder executes, so we only need to register our callback once per view.
    if (!Std::containsKey(pre_hair_strand_buffers, &view)) {
        Std::insert(pre_hair_strand_buffers, &view, std::map<SpResolveToOpaqueBufferId, FRDGTextureRef>());
        graph_builder.AddPostExecuteCallback([&pre_hair_strand_buffers, &view]() -> void {
            Std::remove(pre_hair_strand_buffers, &view);
        });
    }

    // RDG resources store a raw pointer to their name, so we use TEXT(...) instead of Unreal::toTCharPtr(...), see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...)
    // in SpCore/SpProxyIdRenderer.cpp.
    const TCHAR* name = nullptr;
    switch (sp_resolve_to_opaque_buffer_id) {
        case SpResolveToOpaqueBufferId::SceneColor: name = TEXT("SpPreHairStrandSceneColor"); break;
        case SpResolveToOpaqueBufferId::SceneDepth: name = TEXT("SpPreHairStrandSceneDepth"); break;
        case SpResolveToOpaqueBufferId::GBufferA:   name = TEXT("SpPreHairStrandGBufferA");   break;
        case SpResolveToOpaqueBufferId::GBufferB:   name = TEXT("SpPreHairStrandGBufferB");   break;
        case SpResolveToOpaqueBufferId::GBufferC:   name = TEXT("SpPreHairStrandGBufferC");   break;
        case SpResolveToOpaqueBufferId::GBufferD:   name = TEXT("SpPreHairStrandGBufferD");   break;
        case SpResolveToOpaqueBufferId::Velocity:   name = TEXT("SpPreHairStrandVelocity");   break;
        default: SP_ASSERT(false); break;
    }

    FRDGTextureRef scene_texture = getSceneTexture_RenderThread(view, sp_resolve_to_opaque_buffer_id);
    SP_ASSERT(scene_texture->Desc.NumSamples == 1);

    FRDGTextureRef pre_hair_strand_buffer = graph_builder.CreateTexture(scene_texture->Desc, name);
    AddCopyTexturePass(graph_builder, scene_texture, pre_hair_strand_buffer);
    Std::insert(pre_hair_strand_buffers.at(&view), sp_resolve_to_opaque_buffer_id, pre_hair_strand_buffer);
}

FRDGTextureRef SpResolveToOpaqueRenderer::getPreHairStrandBuffer_RenderThread(
    const FSceneView& view,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state,
    SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id)
{
    SP_ASSERT(Std::containsKey(sp_resolve_to_opaque_render_state.pre_hair_strand_buffers_, &view));
    const std::map<SpResolveToOpaqueBufferId, FRDGTextureRef>& pre_hair_strand_buffers = sp_resolve_to_opaque_render_state.pre_hair_strand_buffers_.at(&view);
    SP_ASSERT(Std::containsKey(pre_hair_strand_buffers, sp_resolve_to_opaque_buffer_id));
    FRDGTextureRef pre_hair_strand_buffer = pre_hair_strand_buffers.at(sp_resolve_to_opaque_buffer_id);
    SP_ASSERT(pre_hair_strand_buffer);
    return pre_hair_strand_buffer;
}

void SpResolveToOpaqueRenderer::resolveHairStrandsToOpaque_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    float coverage_threshold = sp_resolve_to_opaque_render_state.render_settings_.HairCoverageThreshold;
    SP_ASSERT(coverage_threshold >= 0.0f && coverage_threshold <= 1.0f);

    // FHairStrandsViewData is only available on FViewInfo, which is a renderer-private type, see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...)
    // in SpCore/SpProxyIdRenderer.cpp.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    if (coverage_threshold == 0.0f || !view_info.HairStrandsViewData.bIsValid || !hasHairStrands_RenderThread(view)) {
        return;
    }

    for (auto sp_resolve_to_opaque_buffer_id : sp_resolve_to_opaque_render_state.output_buffers_) {
        if (!isPreHairStrandBuffer(sp_resolve_to_opaque_buffer_id)) {
            continue;
        }
        restorePreHairStrandBuffer_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state, sp_resolve_to_opaque_buffer_id);
    }
}

void SpResolveToOpaqueRenderer::restorePreHairStrandBuffer_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state,
    SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id)
{
    float coverage_threshold = sp_resolve_to_opaque_render_state.render_settings_.HairCoverageThreshold;
    SP_ASSERT(coverage_threshold > 0.0f && coverage_threshold <= 1.0f);

    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    FRDGTextureRef pre_hair_strand_buffer = getPreHairStrandBuffer_RenderThread(view, sp_resolve_to_opaque_render_state, sp_resolve_to_opaque_buffer_id);
    FRDGTextureRef scene_texture = getSceneTexture_RenderThread(view, sp_resolve_to_opaque_buffer_id);

    bool is_scene_depth = sp_resolve_to_opaque_buffer_id == SpResolveToOpaqueBufferId::SceneDepth;

    const FHairStrandsVisibilityData& visibility_data = view_info.HairStrandsViewData.VisibilityData;
    SP_ASSERT(visibility_data.CoverageTexture);
    SP_ASSERT(visibility_data.TileData.IsValid());

    // Hair coverage is only cleared inside hair tiles, so we only draw hair tiles, see SpProxyIdRenderer::overwriteSceneColorWithHairStrandProxyIds_RenderThread(...)
    // in SpCore/SpProxyIdRenderer.cpp.
    const FHairStrandsTiles::ETileType tile_type = FHairStrandsTiles::ETileType::HairAll;
    const FHairStrandsTiles& tile_data = visibility_data.TileData;

    // Must match the inputs and outputs of MainPS(...) in SpCore/Shaders/SpResolveHairStrandsToOpaque.usf.
    FSpResolveHairStrandsToOpaquePS::FParameters* parameters = graph_builder.AllocParameters<FSpResolveHairStrandsToOpaquePS::FParameters>();
    parameters->TileData.ViewMin             = view_info.ViewRect.Min;
    parameters->TileData.bRectPrimitive      = tile_data.bRectPrimitive;
    parameters->TileData.TileType            = static_cast<uint32>(tile_type);
    parameters->TileData.ViewInvSize         = FVector2f(1.0f/view_info.ViewRect.Width(), 1.0f/view_info.ViewRect.Height());
    parameters->TileData.TileDataBuffer      = tile_data.GetTileBufferSRV(tile_type);
    parameters->TileData.TileIndirectBuffer  = tile_data.TileIndirectDrawBuffer;
    parameters->SpCoverageThreshold          = coverage_threshold;
    parameters->CoverageTexture              = visibility_data.CoverageTexture;
    parameters->SpPreHairStrandSceneTexture = pre_hair_strand_buffer;
    if (is_scene_depth) {
        parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_texture, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthWrite_StencilNop);
    } else {
        parameters->RenderTargets[0] = FRenderTargetBinding(scene_texture, ERenderTargetLoadAction::ELoad);
    }

    FSpResolveHairStrandsToOpaquePS::FPermutationDomain permutation_vector;
    permutation_vector.Set<FSpResolveHairStrandsToOpaquePS::FResolveDepth>(is_scene_depth);

    TShaderMapRef<FSpHairTilePassVS> vertex_shader(view_info.ShaderMap);
    TShaderMapRef<FSpResolveHairStrandsToOpaquePS> pixel_shader(view_info.ShaderMap, permutation_vector);
    const FIntRect view_rect = view_info.ViewRect;

    // Our pixel shader writes depth unconditionally in the pixels that it doesn't discard, so we don't depth test.
    graph_builder.AddPass(
        RDG_EVENT_NAME("SpResolveHairStrandsToOpaque (%s)", scene_texture->Name),
        parameters,
        ERDGPassFlags::Raster,
        [parameters, vertex_shader, pixel_shader, view_rect, tile_type, is_scene_depth](FRHICommandList& rhi_command_list) -> void {
            FGraphicsPipelineStateInitializer graphics_pso_init;
            rhi_command_list.ApplyCachedRenderTargets(graphics_pso_init);
            graphics_pso_init.BlendState                            = TStaticBlendState<>::GetRHI();
            graphics_pso_init.RasterizerState                       = TStaticRasterizerState<>::GetRHI();
            graphics_pso_init.DepthStencilState                     = TStaticDepthStencilState<false, CF_Always>::GetRHI();
            graphics_pso_init.BoundShaderState.VertexDeclarationRHI = GFilterVertexDeclaration.VertexDeclarationRHI;
            graphics_pso_init.BoundShaderState.VertexShaderRHI      = vertex_shader.GetVertexShader();
            graphics_pso_init.BoundShaderState.PixelShaderRHI       = pixel_shader.GetPixelShader();
            graphics_pso_init.PrimitiveType                         = PT_TriangleList;
            if (is_scene_depth) {
                graphics_pso_init.DepthStencilState = TStaticDepthStencilState<true, CF_Always>::GetRHI();
            }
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

void SpResolveToOpaqueRenderer::overwriteGBufferHairNormalsWithVertexNormals_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    if (!sp_resolve_to_opaque_render_state.overwrite_hair_normals_with_vertex_normals_ ||
        !sp_resolve_to_opaque_render_state.output_buffers_.contains(SpResolveToOpaqueBufferId::GBufferA)) {
        return;
    }

    // We assume the legacy GBuffer layout, see SpCore/Shaders/SpOverwriteGBufferHairNormalsWithVertexNormals.usf.
    SP_ASSERT(!Substrate::IsSubstrateEnabled());

    // The visibility maps and dynamic mesh elements are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    SP_ASSERT(view_info.Family);
    SP_ASSERT(view_info.Family->Scene);

    const FScene* scene = view_info.Family->Scene->GetRenderScene();
    SP_ASSERT(scene);

    const FSceneTextures& scene_textures = view_info.GetSceneTextures();
    SP_ASSERT(scene_textures.Depth.Target);
    SP_ASSERT(scene_textures.GBufferA);
    SP_ASSERT(scene_textures.Depth.Target->Desc.NumSamples == 1);

    // Must match the outputs of MainPS(...) in SpCore/Shaders/SpOverwriteGBufferHairNormalsWithVertexNormals.usf.
    FSpMeshPassParameters* parameters = createMeshPassParameters_RenderThread(graph_builder, view);

    parameters->RenderTargets[0]           = FRenderTargetBinding(scene_textures.GBufferA, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_textures.Depth.Target, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthRead_StencilNop);

    // We draw the mesh batches that Unreal's renderer drew in its base pass for this view, see addMainPassMeshBatches_RenderThread(...).
    // We skip primitives that don't have any materials that use the hair shading model, and FSpOverwriteGBufferHairNormalsWithVertexNormalsMeshProcessor::AddMeshBatch(...)
    // ignores the remaining mesh batches whose materials aren't opaque or masked, or don't use the hair shading model.
    // AddSimpleMeshPass(...) calls our lambda immediately, so it's safe to capture by reference.
    AddSimpleMeshPass(
        graph_builder, parameters, scene, view_info, nullptr, RDG_EVENT_NAME("SpOverwriteGBufferHairNormalsWithVertexNormals"), view_info.ViewRect,
        [&view, &view_info, scene, &sp_resolve_to_opaque_render_state](FDynamicPassMeshDrawListContext* draw_list_context) -> void {
            FSpOverwriteGBufferHairNormalsWithVertexNormalsMeshProcessor mesh_processor(scene, &view_info, draw_list_context, sp_resolve_to_opaque_render_state);
            addMainPassMeshBatches_RenderThread(view, mesh_processor, [&view_info](int32_t primitive_index) -> bool {
                return view_info.PrimitiveViewRelevanceMap[primitive_index].ShadingModelMask & (1 << MSM_Hair);
            });
        });
}

void SpResolveToOpaqueRenderer::resolveTranslucentSurfacesToOpaque_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    float hair_opacity_threshold = sp_resolve_to_opaque_render_state.render_settings_.HairOpacityThreshold;
    float translucent_opacity_threshold = sp_resolve_to_opaque_render_state.render_settings_.TranslucentOpacityThreshold;
    SP_ASSERT(hair_opacity_threshold >= 0.0f && hair_opacity_threshold <= 1.0f);
    SP_ASSERT(translucent_opacity_threshold >= 0.0f && translucent_opacity_threshold <= 1.0f);

    // The deferred lighting passes don't support the thin translucent shading model, and Substrate is disabled, see
    // SpCore/Shaders/SpResolveTranslucentSurfacesToOpaque.usf.
    EMaterialShadingModel shading_model = sp_resolve_to_opaque_render_state.shading_model_;
    SP_ASSERT(shading_model < MSM_NUM);
    SP_ASSERT(shading_model != MSM_ThinTranslucent);
    SP_ASSERT(shading_model != MSM_Strata);

    // We assume the legacy GBuffer layout, see getOutputBuffers(...).
    SP_ASSERT(!Substrate::IsSubstrateEnabled());

    // The visibility maps and dynamic mesh elements are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    SP_ASSERT(view_info.Family);
    SP_ASSERT(view_info.Family->Scene);

    const FScene* scene = view_info.Family->Scene->GetRenderScene();
    SP_ASSERT(scene);

    const FSceneTextures& scene_textures = view_info.GetSceneTextures();
    SP_ASSERT(scene_textures.Depth.Target);
    SP_ASSERT(scene_textures.GBufferA);
    SP_ASSERT(scene_textures.GBufferB);
    SP_ASSERT(scene_textures.GBufferC);
    SP_ASSERT(scene_textures.GBufferD);
    SP_ASSERT(scene_textures.Depth.Target->Desc.NumSamples == 1);

    // Our pixel shader always writes GBufferA-D, so we always bind them, in the order that our pixel shader writes them,
    // and our blend state disables writes to the GBuffer textures that we don't resolve, see getBlendState(...). Our
    // pixel shader only writes scene color if overwrite_scene_color_ is set, and only writes velocity if we resolve the
    // velocity texture, so we only bind them in these cases, after the GBuffer textures and in this order. Must match
    // the outputs of MainPS(...) in SpCore/Shaders/SpResolveTranslucentSurfacesToOpaque.usf.
    FSpMeshPassParameters* parameters = createMeshPassParameters_RenderThread(graph_builder, view);
    parameters->RenderTargets[0]           = FRenderTargetBinding(scene_textures.GBufferA, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets[1]           = FRenderTargetBinding(scene_textures.GBufferB, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets[2]           = FRenderTargetBinding(scene_textures.GBufferC, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets[3]           = FRenderTargetBinding(scene_textures.GBufferD, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_textures.Depth.Target, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthWrite_StencilNop);
    int render_target_index = 4;
    if (sp_resolve_to_opaque_render_state.overwrite_scene_color_) {
        SP_ASSERT(scene_textures.Color.Target);
        parameters->RenderTargets[render_target_index++] = FRenderTargetBinding(scene_textures.Color.Target, ERenderTargetLoadAction::ELoad);
    }
    if (sp_resolve_to_opaque_render_state.output_buffers_.contains(SpResolveToOpaqueBufferId::Velocity)) {
        SP_ASSERT(scene_textures.Velocity);
        parameters->RenderTargets[render_target_index++] = FRenderTargetBinding(scene_textures.Velocity, ERenderTargetLoadAction::ELoad);
    }

    FRHIBlendState* blend_state = getBlendState(sp_resolve_to_opaque_render_state);

    // We draw the translucent mesh batches that Unreal's renderer drew (or would have drawn) in its translucency pass
    // for this view, see addMainPassMeshBatches_RenderThread(...). FSpResolveTranslucentSurfacesToOpaqueMeshProcessor::AddMeshBatch(...)
    // ignores mesh batches that aren't translucent. AddSimpleMeshPass(...) calls our lambda immediately, so it's safe to
    // capture by reference.
    AddSimpleMeshPass(
        graph_builder, parameters, scene, view_info, nullptr, RDG_EVENT_NAME("SpResolveTranslucentSurfacesToOpaque"), view_info.ViewRect,
        [&view, &view_info, scene, blend_state, &sp_resolve_to_opaque_render_state](FDynamicPassMeshDrawListContext* draw_list_context) -> void {
            FSpResolveTranslucentSurfacesToOpaqueMeshProcessor mesh_processor(scene, &view_info, draw_list_context, blend_state, sp_resolve_to_opaque_render_state);
            addMainPassMeshBatches_RenderThread(view, mesh_processor, [&view_info](int32_t primitive_index) -> bool {
                return view_info.PrimitiveViewRelevanceMap[primitive_index].HasTranslucency();
            });
        });
}

void SpResolveToOpaqueRenderer::clearUnproducedOutputBuffers_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    // The scene textures are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);
    const FSceneTextures& scene_textures = view_info.GetSceneTextures();

    // If Unreal's renderer draws into these textures later, it loads our cleared values instead of clearing them, because
    // they have been produced, which gives the same result, see FSceneRenderer::RenderVelocities(...) in
    // Engine/Source/Runtime/Renderer/Private/VelocityRendering.cpp and FSceneRenderer::RenderCustomDepthPass(...) in
    // Engine/Source/Runtime/Renderer/Private/CustomDepthRendering.cpp.
    if (sp_resolve_to_opaque_render_state.output_buffers_.contains(SpResolveToOpaqueBufferId::Velocity)) {
        SP_ASSERT(scene_textures.Velocity);
        if (!HasBeenProduced(scene_textures.Velocity)) {
            AddClearRenderTargetPass(graph_builder, scene_textures.Velocity);
        }
    }

    if (sp_resolve_to_opaque_render_state.output_buffers_.contains(SpResolveToOpaqueBufferId::CustomDepth)) {
        SP_ASSERT(scene_textures.CustomDepth.IsValid());
        SP_ASSERT(!scene_textures.CustomDepth.bSeparateStencilBuffer);
        if (!HasBeenProduced(scene_textures.CustomDepth.Depth)) {
            AddClearDepthStencilPass(graph_builder, scene_textures.CustomDepth.Depth);

            // Unreal's renderer only creates the custom stencil SRV after drawing into custom depth, but it binds the
            // SRV to the scene texture uniform buffer whenever custom depth has been produced, so we create it like
            // Unreal's renderer does (see FSceneRenderer::RenderCustomDepthPass(...) in Engine/Source/Runtime/Renderer/Private/CustomDepthRendering.cpp
            // and SetupSceneTextureUniformParameters(...) in Engine/Source/Runtime/Renderer/Private/SceneTextures.cpp).
            // The scene textures are owned by the view family, which is a FViewFamilyInfo (a renderer-private type),
            // and the view only has a const pointer to it.
            SP_ASSERT(!IsOpenGLPlatform(view_info.GetShaderPlatform()));
            FSceneTextures& mutable_scene_textures = const_cast<FViewFamilyInfo*>(static_cast<const FViewFamilyInfo*>(view.Family))->GetSceneTextures();
            SP_ASSERT(!mutable_scene_textures.CustomDepth.Stencil);
            mutable_scene_textures.CustomDepth.Stencil = graph_builder.CreateSRV(FRDGTextureSRVDesc::CreateWithPixelFormat(scene_textures.CustomDepth.Depth, PF_X24_G8));
        }
    }
}

void SpResolveToOpaqueRenderer::drawHairStrandsIntoCustomDepth_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    float coverage_threshold = sp_resolve_to_opaque_render_state.render_settings_.HairCoverageThreshold;
    SP_ASSERT(coverage_threshold >= 0.0f && coverage_threshold <= 1.0f);

    int32 custom_stencil_value = sp_resolve_to_opaque_render_state.render_settings_.HairStrandsCustomStencilValue;
    SP_ASSERT(custom_stencil_value >= 0 && custom_stencil_value <= 255);

    // FHairStrandsViewData is only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    if (!sp_resolve_to_opaque_render_state.render_settings_.bRenderHairStrandsInCustomDepthStencil ||
        !sp_resolve_to_opaque_render_state.output_buffers_.contains(SpResolveToOpaqueBufferId::CustomDepth) ||
        !view_info.HairStrandsViewData.bIsValid ||
        !hasHairStrands_RenderThread(view)) {
        return;
    }

    const FCustomDepthTextures& custom_depth_textures = view_info.GetSceneTextures().CustomDepth;
    SP_ASSERT(custom_depth_textures.IsValid());
    SP_ASSERT(!custom_depth_textures.bSeparateStencilBuffer);

    const FHairStrandsVisibilityData& visibility_data = view_info.HairStrandsViewData.VisibilityData;
    SP_ASSERT(visibility_data.CoverageTexture);
    SP_ASSERT(visibility_data.HairOnlyDepthTexture);
    SP_ASSERT(visibility_data.TileData.IsValid());

    // Hair coverage is only cleared inside hair tiles, so we only draw hair tiles, see restorePreHairStrandBuffer_RenderThread(...).
    const FHairStrandsTiles::ETileType tile_type = FHairStrandsTiles::ETileType::HairAll;
    const FHairStrandsTiles& tile_data = visibility_data.TileData;

    // Must match the inputs and outputs of MainCustomDepthPS(...) in SpCore/Shaders/SpResolveHairStrandsToOpaque.usf.
    FSpDrawHairStrandsIntoCustomDepthPS::FParameters* parameters = graph_builder.AllocParameters<FSpDrawHairStrandsIntoCustomDepthPS::FParameters>();
    parameters->TileData.ViewMin            = view_info.ViewRect.Min;
    parameters->TileData.bRectPrimitive     = tile_data.bRectPrimitive;
    parameters->TileData.TileType           = static_cast<uint32>(tile_type);
    parameters->TileData.ViewInvSize        = FVector2f(1.0f/view_info.ViewRect.Width(), 1.0f/view_info.ViewRect.Height());
    parameters->TileData.TileDataBuffer     = tile_data.GetTileBufferSRV(tile_type);
    parameters->TileData.TileIndirectBuffer = tile_data.TileIndirectDrawBuffer;
    parameters->SpCoverageThreshold         = coverage_threshold;
    parameters->CoverageTexture             = visibility_data.CoverageTexture;
    parameters->HairOnlyDepthTexture        = visibility_data.HairOnlyDepthTexture;
    parameters->RenderTargets.DepthStencil  = FDepthStencilBinding(custom_depth_textures.Depth, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthWrite_StencilWrite);

    TShaderMapRef<FSpHairTilePassVS> vertex_shader(view_info.ShaderMap);
    TShaderMapRef<FSpDrawHairStrandsIntoCustomDepthPS> pixel_shader(view_info.ShaderMap);
    const FIntRect view_rect = view_info.ViewRect;

    // We depth test against custom depth, like Unreal's renderer does when it draws primitives into custom depth, and we
    // write custom stencil with a full write mask, i.e., like a primitive whose custom stencil write mask is SM_Default,
    // see getCustomDepthStencilState(...).
    bool write_stencil = GetCustomDepthMode() == ECustomDepthMode::EnabledWithStencil;
    FRHIDepthStencilState* depth_stencil_state = getCustomDepthStencilState(write_stencil, SM_Default);
    uint32 stencil_ref = write_stencil ? static_cast<uint32>(custom_stencil_value) : 0;

    graph_builder.AddPass(
        RDG_EVENT_NAME("SpDrawHairStrandsIntoCustomDepth"),
        parameters,
        ERDGPassFlags::Raster,
        [parameters, vertex_shader, pixel_shader, view_rect, tile_type, depth_stencil_state, stencil_ref](FRHICommandList& rhi_command_list) -> void {
            FGraphicsPipelineStateInitializer graphics_pso_init;
            rhi_command_list.ApplyCachedRenderTargets(graphics_pso_init);
            graphics_pso_init.BlendState                            = TStaticBlendState<CW_NONE>::GetRHI();
            graphics_pso_init.RasterizerState                       = TStaticRasterizerState<>::GetRHI();
            graphics_pso_init.DepthStencilState                     = depth_stencil_state;
            graphics_pso_init.BoundShaderState.VertexDeclarationRHI = GFilterVertexDeclaration.VertexDeclarationRHI;
            graphics_pso_init.BoundShaderState.VertexShaderRHI      = vertex_shader.GetVertexShader();
            graphics_pso_init.BoundShaderState.PixelShaderRHI       = pixel_shader.GetPixelShader();
            graphics_pso_init.PrimitiveType                         = PT_TriangleList;
            if (parameters->TileData.bRectPrimitive > 0) {
                graphics_pso_init.PrimitiveType = PT_RectList;
            }
            SetGraphicsPipelineState(rhi_command_list, graphics_pso_init, stencil_ref);

            rhi_command_list.SetViewport(view_rect.Min.X, view_rect.Min.Y, 0.0f, view_rect.Max.X, view_rect.Max.Y, 1.0f);
            SetShaderParameters(rhi_command_list, vertex_shader, vertex_shader.GetVertexShader(), parameters->TileData);
            SetShaderParameters(rhi_command_list, pixel_shader, pixel_shader.GetPixelShader(), *parameters);
            rhi_command_list.SetStreamSource(0, nullptr, 0);
            rhi_command_list.DrawPrimitiveIndirect(parameters->TileData.TileIndirectBuffer->GetRHI(), FHairStrandsTiles::GetIndirectDrawArgOffset(tile_type));
        });
}

void SpResolveToOpaqueRenderer::drawTranslucentSurfacesIntoCustomDepth_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    float hair_opacity_threshold = sp_resolve_to_opaque_render_state.render_settings_.HairOpacityThreshold;
    float translucent_opacity_threshold = sp_resolve_to_opaque_render_state.render_settings_.TranslucentOpacityThreshold;
    SP_ASSERT(hair_opacity_threshold >= 0.0f && hair_opacity_threshold <= 1.0f);
    SP_ASSERT(translucent_opacity_threshold >= 0.0f && translucent_opacity_threshold <= 1.0f);

    if (!sp_resolve_to_opaque_render_state.output_buffers_.contains(SpResolveToOpaqueBufferId::CustomDepth)) {
        return;
    }

    // The visibility maps and dynamic mesh elements are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    SP_ASSERT(view_info.Family);
    SP_ASSERT(view_info.Family->Scene);

    const FScene* scene = view_info.Family->Scene->GetRenderScene();
    SP_ASSERT(scene);

    const FCustomDepthTextures& custom_depth_textures = view_info.GetSceneTextures().CustomDepth;
    SP_ASSERT(custom_depth_textures.IsValid());
    SP_ASSERT(!custom_depth_textures.bSeparateStencilBuffer);

    // Must match the outputs of MainCustomDepthPS(...) in SpCore/Shaders/SpResolveTranslucentSurfacesToOpaque.usf.
    FSpMeshPassParameters* parameters = createMeshPassParameters_RenderThread(graph_builder, view);
    parameters->RenderTargets.DepthStencil = FDepthStencilBinding(custom_depth_textures.Depth, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthWrite_StencilWrite);

    // We draw the translucent mesh batches that Unreal's renderer drew (or would have drawn) in its translucency pass
    // for this view, and that render custom depth, see addMainPassMeshBatches_RenderThread(...). FSpDrawTranslucentSurfacesIntoCustomDepthMeshProcessor::AddMeshBatch(...)
    // ignores the remaining mesh batches that aren't translucent or don't render custom depth. AddSimpleMeshPass(...)
    // calls our lambda immediately, so it's safe to capture by reference.
    AddSimpleMeshPass(
        graph_builder, parameters, scene, view_info, nullptr, RDG_EVENT_NAME("SpDrawTranslucentSurfacesIntoCustomDepth"), view_info.ViewRect,
        [&view, &view_info, scene, &sp_resolve_to_opaque_render_state](FDynamicPassMeshDrawListContext* draw_list_context) -> void {
            FSpDrawTranslucentSurfacesIntoCustomDepthMeshProcessor mesh_processor(scene, &view_info, draw_list_context, sp_resolve_to_opaque_render_state);
            addMainPassMeshBatches_RenderThread(view, mesh_processor, [&view_info](int32_t primitive_index) -> bool {
                const FPrimitiveViewRelevance& primitive_view_relevance = view_info.PrimitiveViewRelevanceMap[primitive_index];
                return primitive_view_relevance.bRenderCustomDepth && primitive_view_relevance.HasTranslucency();
            });
        });
}

void SpResolveToOpaqueRenderer::writeMissingVelocityWithCameraMotion_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    if (!sp_resolve_to_opaque_render_state.output_buffers_.contains(SpResolveToOpaqueBufferId::Velocity)) {
        return;
    }

    // The scene textures are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);
    const FSceneTextures& scene_textures = view_info.GetSceneTextures();
    SP_ASSERT(scene_textures.Depth.Resolve);
    SP_ASSERT(scene_textures.Velocity);

    // Must match the inputs and outputs of MainCS(...) in SpCore/Shaders/SpWriteMissingVelocityWithCameraMotion.usf.
    FSpWriteMissingVelocityWithCameraMotionCS::FParameters* parameters = graph_builder.AllocParameters<FSpWriteMissingVelocityWithCameraMotionCS::FParameters>();
    parameters->View              = view_info.ViewUniformBuffer;
    parameters->SceneDepthTexture = scene_textures.Depth.Resolve;
    parameters->RWVelocityTexture = graph_builder.CreateUAV(scene_textures.Velocity);

    TShaderMapRef<FSpWriteMissingVelocityWithCameraMotionCS> compute_shader(view_info.ShaderMap);
    FIntVector group_count = FComputeShaderUtils::GetGroupCount(view_info.ViewRect.Size(), FSpWriteMissingVelocityWithCameraMotionCS::ThreadGroupSize);

    FComputeShaderUtils::AddPass(graph_builder, RDG_EVENT_NAME("SpWriteMissingVelocityWithCameraMotion"), compute_shader, parameters, group_count);
}

bool SpResolveToOpaqueRenderer::isPreHairStrandBuffer(SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id)
{
    return sp_resolve_to_opaque_buffer_id != SpResolveToOpaqueBufferId::CustomDepth;
}

FRDGTextureRef SpResolveToOpaqueRenderer::getSceneTexture_RenderThread(const FSceneView& view, SpResolveToOpaqueBufferId sp_resolve_to_opaque_buffer_id)
{
    // The scene textures are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);
    const FSceneTextures& scene_textures = view_info.GetSceneTextures();

    FRDGTextureRef scene_texture = nullptr;
    switch (sp_resolve_to_opaque_buffer_id) {
        case SpResolveToOpaqueBufferId::SceneColor:  scene_texture = scene_textures.Color.Target;      break;
        case SpResolveToOpaqueBufferId::SceneDepth:  scene_texture = scene_textures.Depth.Target;      break;
        case SpResolveToOpaqueBufferId::GBufferA:    scene_texture = scene_textures.GBufferA;          break;
        case SpResolveToOpaqueBufferId::GBufferB:    scene_texture = scene_textures.GBufferB;          break;
        case SpResolveToOpaqueBufferId::GBufferC:    scene_texture = scene_textures.GBufferC;          break;
        case SpResolveToOpaqueBufferId::GBufferD:    scene_texture = scene_textures.GBufferD;          break;
        case SpResolveToOpaqueBufferId::Velocity:    scene_texture = scene_textures.Velocity;          break;
        case SpResolveToOpaqueBufferId::CustomDepth: scene_texture = scene_textures.CustomDepth.Depth; break;
        default: SP_ASSERT(false); break;
    }
    SP_ASSERT(scene_texture);
    return scene_texture;
}

FRHIBlendState* SpResolveToOpaqueRenderer::getBlendState(const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state)
{
    const std::set<SpResolveToOpaqueBufferId>& output_buffers = sp_resolve_to_opaque_render_state.output_buffers_;
    bool write_base_color = sp_resolve_to_opaque_render_state.write_base_color_;

    // GBufferC.rgb stores base color, and GBufferC.a stores indirect irradiance and material AO, see EncodeGBuffer(...)
    // in Engine/Shaders/Private/DeferredShadingCommon.ush.
    EColorWriteMask gbuffer_c_write_mask = write_base_color ? CW_RGBA : CW_ALPHA;

    std::array<EColorWriteMask, 4> write_masks = {
        output_buffers.contains(SpResolveToOpaqueBufferId::GBufferA) ? CW_RGBA : CW_NONE,
        output_buffers.contains(SpResolveToOpaqueBufferId::GBufferB) ? CW_RGBA : CW_NONE,
        output_buffers.contains(SpResolveToOpaqueBufferId::GBufferC) ? gbuffer_c_write_mask : CW_NONE,
        output_buffers.contains(SpResolveToOpaqueBufferId::GBufferD) ? CW_RGBA : CW_NONE};

    return getStaticBlendStateWriteMask(write_masks);
}

//
// ASpResolveToOpaqueRendererVisualizer
//

ASpResolveToOpaqueRendererVisualizer::ASpResolveToOpaqueRendererVisualizer()
{
    SP_LOG_CURRENT_FUNCTION();

    updateCanEditCustomDepthSettings();
}

ASpResolveToOpaqueRendererVisualizer::~ASpResolveToOpaqueRendererVisualizer()
{
    SP_LOG_CURRENT_FUNCTION();
}

void ASpResolveToOpaqueRendererVisualizer::BeginDestroy()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpRendererVisualizer::BeginDestroy();
}

void ASpResolveToOpaqueRendererVisualizer::BeginPlay()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpRendererVisualizer::BeginPlay();
}

void ASpResolveToOpaqueRendererVisualizer::EndPlay(const EEndPlayReason::Type end_play_reason)
{
    SP_LOG_CURRENT_FUNCTION();
    ASpRendererVisualizer::EndPlay(end_play_reason);
}

void ASpResolveToOpaqueRendererVisualizer::Destroyed()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpRendererVisualizer::Destroyed();
}

#if WITH_EDITOR // defined in an auto-generated header
    void ASpResolveToOpaqueRendererVisualizer::PostEditChangeProperty(FPropertyChangedEvent& property_changed_event)
    {
        ASpRendererVisualizer::PostEditChangeProperty(property_changed_event);

        updateCanEditCustomDepthSettings();
    }
#endif

void ASpResolveToOpaqueRendererVisualizer::initializeImpl()
{
    // If HairCoverageThreshold is greater than 0, SpResolveToOpaqueRenderer::getOutputBuffers(...) requires
    // r.HairStrands.WriteGBufferData=3 to resolve GBufferC or GBufferD, so we set it while the visualizer is initialized,
    // like USpSceneCaptureComponent2D does, and restore the previous value when it is terminated.
    bool verbose = true;
    std::string tag = "";
    bool set_with_current_priority = true;
    scoped_console_variable_ = ScopedConsoleVariable("r.HairStrands.WriteGBufferData", 3, verbose, ECVF_SetByCode, tag, set_with_current_priority);
}

void ASpResolveToOpaqueRendererVisualizer::terminateImpl()
{
    scoped_console_variable_ = ScopedConsoleVariable(); // restores the console variable if we're the last ScopedConsoleVariable object for it
}

void ASpResolveToOpaqueRendererVisualizer::updateRenderState()
{
    // Snapshot our UPROPERTYs every tick, so they can be adjusted interactively in the editor. getOutputBuffers(...)
    // reads console variables, so we call it here on the game thread. We only call it if bEnableSpRendering is set,
    // because it asserts that the console variables let us resolve hair strands, which isn't required when we don't
    // render, e.g., when comparing against Unreal's renderer.

    FSpResolveToOpaqueRenderSettings sp_resolve_to_opaque_render_settings = ResolveToOpaqueRenderSettings;
    std::set<SpResolveToOpaqueBufferId> sp_resolve_to_opaque_output_buffers;
    if (bEnableSpRendering) {
        sp_resolve_to_opaque_output_buffers = SpResolveToOpaqueRenderer::getOutputBuffers({SceneTexture.GetValue()}, sp_resolve_to_opaque_render_settings);
    }

    ENQUEUE_RENDER_COMMAND(SpUpdateResolveToOpaqueRenderState)(
        [this, sp_resolve_to_opaque_render_settings, sp_resolve_to_opaque_output_buffers](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            SpResolveToOpaqueRenderer::updateSpResolveToOpaqueRenderState_RenderThread(
                rhi_command_list_immediate, sp_resolve_to_opaque_render_state_rt_, sp_resolve_to_opaque_render_settings, sp_resolve_to_opaque_output_buffers);
        });
}

void ASpResolveToOpaqueRendererVisualizer::resetRenderState_RenderThread()
{
    sp_resolve_to_opaque_render_state_rt_ = SpResolveToOpaqueRenderState();
}

void ASpResolveToOpaqueRendererVisualizer::setupViewImpl(FSceneViewFamily& view_family, FSceneView& view)
{
    // We disable anti-aliasing, so the scene texture is displayed without being blended across pixels or across frames.
    // Unreal chooses view's anti-aliasing method in the FSceneView constructor before calling this function (see
    // FSceneView::SetupAntiAliasingMethod() in Engine/Source/Runtime/Engine/Private/SceneView.cpp), so setting the
    // AntiAliasing show flag isn't enough, and we also need to set view's anti-aliasing method directly. A temporal
    // upscale requires a temporal anti-aliasing method, so we fall back to a spatial upscale (see the FSceneView
    // constructor and FSceneView::VerifyMembersChecks() in SceneView.cpp).
    view_family.EngineShowFlags.SetAntiAliasing(false);
    view.AntiAliasingMethod = AAM_None;
    if (view.PrimaryScreenPercentageMethod == EPrimaryScreenPercentageMethod::TemporalUpscale) {
        view.PrimaryScreenPercentageMethod = EPrimaryScreenPercentageMethod::SpatialUpscale;
    }

    // We only recreate our material when SceneTexture changes, so it can be adjusted interactively in the editor. When
    // we recreate our material, we reset VisualizerInputMin, VisualizerInputMax, and VisualizerMaxFlowMagnitude to the
    // material's default values.
    ESceneTextureId scene_texture = SceneTexture.GetValue();
    if (!VisualizerMaterial || scene_texture != scene_texture_) {
        std::string path = SpRendererUtils::getMaterialPath(SpRendererUtils::getSceneTextureName(scene_texture) + "_Visualizer");
        UMaterialInterface* material = LoadObject<UMaterialInterface>(nullptr, Unreal::toTCharPtr(path));
        SP_ASSERT(material);
        VisualizerMaterial = UMaterialInstanceDynamic::Create(material, this);
        SP_ASSERT(VisualizerMaterial);
        scene_texture_ = scene_texture;

        bool has_input_min = material->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("InputMin")), VisualizerInputMin);
        bool has_input_max = material->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("InputMax")), VisualizerInputMax);
        SP_ASSERT(has_input_min == has_input_max);
        bVisualizerMaterialHasInputRange = has_input_min;

        bVisualizerMaterialHasMaxFlowMagnitude = material->GetScalarParameterValue(FHashedMaterialParameterInfo(TEXT("MaxFlowMagnitude")), VisualizerMaxFlowMagnitude);
    }

    if (bVisualizerMaterialHasInputRange) {
        VisualizerMaterial->SetScalarParameterValue(TEXT("InputMin"), VisualizerInputMin);
        VisualizerMaterial->SetScalarParameterValue(TEXT("InputMax"), VisualizerInputMax);
    }

    if (bVisualizerMaterialHasMaxFlowMagnitude) {
        VisualizerMaterial->SetScalarParameterValue(TEXT("MaxFlowMagnitude"), VisualizerMaxFlowMagnitude);
    }

    // Unreal's editor viewport gathers post-process materials before it calls our scene view extension, see
    // FEditorViewportClient::CalcSceneView(...) in Engine/Source/Editor/UnrealEd/Private/EditorViewportClient.cpp, so
    // we add our material to view directly instead of adding it to a FPostProcessSettings::WeightedBlendables.
    VisualizerMaterial->OverrideBlendableSettings(view, 1.0f);
}

void ASpResolveToOpaqueRendererVisualizer::postRenderBasePassDeferredImpl_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets)
{
    SpResolveToOpaqueRenderer::postRenderBasePassDeferred_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state_rt_);
}

void ASpResolveToOpaqueRendererVisualizer::prePostProcessPassImpl_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs)
{
    SpResolveToOpaqueRenderer::prePostProcessPass_RenderThread(graph_builder, view, inputs, sp_resolve_to_opaque_render_state_rt_);
}

void ASpResolveToOpaqueRendererVisualizer::updateCanEditCustomDepthSettings()
{
    ResolveToOpaqueRenderSettings.bCanEditCustomDepthSettings = SceneTexture == PPI_CustomDepth || SceneTexture == PPI_CustomStencil;
}
