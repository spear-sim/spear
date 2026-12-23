//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpLightingOnlyRenderer.h"

#include <stdint.h> // int32_t

#include <string>

#include <Engine/Engine.h>                 // GEngine
#include <Engine/EngineBaseTypes.h>        // ETickingGroup
#include <Engine/EngineTypes.h>            // EEndPlayReason, MSM_Hair
#include <Engine/World.h>                  // UWorld
#include <GameFramework/Actor.h>
#include <GlobalShader.h>                  // FGlobalShader, GetGlobalShaderMap, IMPLEMENT_GLOBAL_SHADER
#include <HAL/IConsoleManager.h>           // ECVF_SetByCode
#include <MaterialDomain.h>                // MD_Surface
#include <MaterialShared.h>                // FMaterial, FMaterialShaders, FMaterialShaderTypes, IsOpaqueOrMaskedBlendMode, IsTranslucentBlendMode
#include <Materials/MaterialRenderProxy.h> // FMaterialRenderProxy
#include <Math/Vector4.h>                  // FVector4f
#include <MeshBatch.h>                     // FMeshBatch
#include <MeshMaterialShader.h>            // FMeshMaterialShader, FMeshMaterialShaderElementData, FMeshMaterialShaderPermutationParameters
#include <MeshPassProcessor.h>             // FMeshPassProcessor, FMeshPassProcessorRenderState, TMeshProcessorShaders
#include <MeshPassProcessor.inl>           // FMeshPassProcessor::BuildMeshDrawCommands
#include <PixelShaderUtils.h>              // FPixelShaderUtils
#include <PrimitiveSceneInfo.h>            // FPrimitiveSceneInfo
#include <PrimitiveSceneProxy.h>           // FPrimitiveSceneProxy
#include <PrimitiveViewRelevance.h>        // FPrimitiveViewRelevance
#include <RenderGraphBuilder.h>            // FRDGBuilder
#include <RenderGraphEvent.h>              // RDG_EVENT_NAME
#include <RenderGraphFwd.h>                // FRDGTextureRef
#include <RenderGraphUtils.h>              // AddCopyTexturePass
#include <RenderingThread.h>               // ENQUEUE_RENDER_COMMAND, FlushRenderingCommands
#include <RenderUtils.h>                   // Substrate::IsSubstrateEnabled
#include <RHICommandList.h>                // FRHICommandListImmediate
#include <RHIDefinitions.h>                // CF_DepthNearOrEqual, ERenderTargetLoadAction, SF_Pixel, SF_Vertex, TexCreate_ShaderResource
#include <RHIResources.h>                  // FClearValueBinding, FExclusiveDepthStencil, FRDGTextureDesc
#include <RHIStaticStates.h>               // CW_RGB, TStaticBlendState, TStaticDepthStencilState
#include <SceneInterface.h>
#include <SceneManagement.h>               // FMeshBatchAndRelevance
#include <SceneRendererInterface.h>        // GetSceneUniformBufferRef
#include <SceneTextures.h>                 // FSceneTextures
#include <SceneUniformBuffer.h>            // FSceneUniformParameters
#include <SceneView.h>                     // FSceneView, FViewShaderParameters, FViewUniformShaderParameters
#include <SceneViewExtension.h>            // FSceneViewExtensions
#include <ShaderParameterMacros.h>         // BEGIN_SHADER_PARAMETER_STRUCT, FDepthStencilBinding, FRenderTargetBinding, RENDER_TARGET_BINDING_SLOTS
#include <ShaderParameterStruct.h>         // SHADER_USE_PARAMETER_STRUCT
#include <ShowFlags.h>                     // FEngineShowFlags
#include <SimpleMeshDrawCommandPass.h>     // AddSimpleMeshPass, FDynamicPassMeshDrawListContext, FInstanceCullingDrawParams
#include <StaticMeshBatch.h>               // FStaticMeshBatch

// private headers need custom include paths in SpModuleRules.Build.cs
#include <ScenePrivate.h>     // FScene
#include <ScenePrivateBase.h> // FSceneSetBitIterator
#include <SceneRendering.h>   // FViewInfo

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/ScopedConsoleVariable.h"
#include "SpCore/SpSceneViewExtension.h"
#include "SpCore/Unreal.h"

//
// Shader compilation helper functions
//

// We compile our shaders for every translucent surface material, except for Nanite vertex factories, because Nanite
// doesn't support translucent materials. We assume the legacy GBuffer layout, see SpCore/Shaders/SpDrawTranslucentSurfacesIntoGBuffer.usf.
static bool shouldCompileDrawTranslucentSurfacesIntoGBufferShader(const FMeshMaterialShaderPermutationParameters& parameters)
{
    return
        !Substrate::IsSubstrateEnabled() &&
        !parameters.VertexFactoryType->SupportsNaniteRendering() &&
        parameters.MaterialParameters.MaterialDomain == MD_Surface &&
        IsTranslucentBlendMode(parameters.MaterialParameters);
}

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

//
// SPEAR lighting-only rendering for hair surfaces
//

// Adapted from FSpDrawTranslucentSurfacesIntoGBufferVS.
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

// Adapted from FSpDrawTranslucentSurfacesIntoGBufferPS.
class FSpOverwriteGBufferHairNormalsWithVertexNormalsPS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpOverwriteGBufferHairNormalsWithVertexNormalsPS, MeshMaterial);
public:
    FSpOverwriteGBufferHairNormalsWithVertexNormalsPS() = default;
    FSpOverwriteGBufferHairNormalsWithVertexNormalsPS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer) {}

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileOverwriteGBufferHairNormalsWithVertexNormalsShader(parameters);
    }
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpOverwriteGBufferHairNormalsWithVertexNormalsPS, TEXT("/Plugin/SpCore/SpOverwriteGBufferHairNormalsWithVertexNormals.usf"), TEXT("MainPS"), SF_Pixel);

// Adapted from FSpDrawTranslucentSurfacesIntoGBufferMeshProcessor.
class FSpOverwriteGBufferHairNormalsWithVertexNormalsMeshProcessor : public FMeshPassProcessor
{
public:
    FSpOverwriteGBufferHairNormalsWithVertexNormalsMeshProcessor(const FScene* scene, const FSceneView* view, FMeshPassDrawListContext* draw_list_context)
        : FMeshPassProcessor(EMeshPass::Num, scene, view->GetFeatureLevel(), view, draw_list_context)
    {
        // We only overwrite the stored normal in GBufferA.rgb, and we keep the per-object data that the base pass stored
        // in GBufferA.a. We don't write depth, and we only draw where our depth matches the depth that the base pass
        // wrote, so we only draw the hair surfaces that are visible in the GBuffer.
        render_state_.SetBlendState(TStaticBlendState<CW_RGB>::GetRHI());
        render_state_.SetDepthStencilState(TStaticDepthStencilState<false, CF_DepthNearOrEqual>::GetRHI());
    }

    // Walk the material's fallback chain until we find a material whose shaders are available, see FSpDrawTranslucentSurfacesIntoGBufferMeshProcessor::AddMeshBatch(...).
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

        FMeshMaterialShaderElementData shader_element_data;
        shader_element_data.InitializeMeshMaterialData(ViewIfDynamicMeshCommand, primitive_scene_proxy, mesh_batch, static_mesh_id, false);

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

    FMeshPassProcessorRenderState render_state_;
};

// See FSpOverwriteSceneColorWithMeshProxyIdsPassParameters in SpCore/SpProxyIdRenderer.cpp.
BEGIN_SHADER_PARAMETER_STRUCT(FSpOverwriteGBufferHairNormalsWithVertexNormalsPassParameters, )
    SHADER_PARAMETER_STRUCT_INCLUDE(FViewShaderParameters, View)
    SHADER_PARAMETER_RDG_UNIFORM_BUFFER(FSceneUniformParameters, Scene)
    SHADER_PARAMETER_STRUCT_INCLUDE(FInstanceCullingDrawParams, InstanceCullingDrawParams)
    RENDER_TARGET_BINDING_SLOTS()
END_SHADER_PARAMETER_STRUCT()

//
// SPEAR lighting-only rendering for translucent surfaces
//

class FSpDrawTranslucentSurfacesIntoGBufferShaderElementData : public FMeshMaterialShaderElementData
{
public:
    float opacity_threshold_ = 0.0f;
};

// Adapted from FSpOverwriteSceneColorWithHairCardAndMeshProxyIdsVS in SpCore/SpProxyIdRenderer.cpp.
class FSpDrawTranslucentSurfacesIntoGBufferVS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpDrawTranslucentSurfacesIntoGBufferVS, MeshMaterial);
public:
    FSpDrawTranslucentSurfacesIntoGBufferVS() = default;
    FSpDrawTranslucentSurfacesIntoGBufferVS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer) {}

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileDrawTranslucentSurfacesIntoGBufferShader(parameters);
    }
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpDrawTranslucentSurfacesIntoGBufferVS, TEXT("/Plugin/SpCore/SpDrawTranslucentSurfacesIntoGBuffer.usf"), TEXT("MainVS"), SF_Vertex);

// Adapted from FSpOverwriteSceneColorWithMeshProxyIdsPS in SpCore/SpProxyIdRenderer.cpp.
class FSpDrawTranslucentSurfacesIntoGBufferPS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpDrawTranslucentSurfacesIntoGBufferPS, MeshMaterial);
public:
    FSpDrawTranslucentSurfacesIntoGBufferPS() = default;
    FSpDrawTranslucentSurfacesIntoGBufferPS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer)
    {
        // SPF_Optional because the shader compiler can remove our parameters from materials that discard every pixel,
        // see FSpOverwriteSceneColorWithMeshProxyIdsPS::FSpOverwriteSceneColorWithMeshProxyIdsPS(...) in SpCore/SpProxyIdRenderer.cpp.
        SpOpacityThreshold.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpOpacityThreshold"), SPF_Optional);
    }

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileDrawTranslucentSurfacesIntoGBufferShader(parameters);
    }

    void GetShaderBindings(
        const FScene* scene,
        ERHIFeatureLevel::Type feature_level,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        const FSpDrawTranslucentSurfacesIntoGBufferShaderElementData& shader_element_data,
        FMeshDrawSingleShaderBindings& shader_bindings) const
    {
        FMeshMaterialShader::GetShaderBindings(scene, feature_level, primitive_scene_proxy, material_render_proxy, material, shader_element_data, shader_bindings);
        shader_bindings.Add(SpOpacityThreshold, shader_element_data.opacity_threshold_);
    }

    LAYOUT_FIELD(FShaderParameter, SpOpacityThreshold);
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpDrawTranslucentSurfacesIntoGBufferPS, TEXT("/Plugin/SpCore/SpDrawTranslucentSurfacesIntoGBuffer.usf"), TEXT("MainPS"), SF_Pixel);

// Adapted from FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor in SpCore/SpProxyIdRenderer.cpp.
class FSpDrawTranslucentSurfacesIntoGBufferMeshProcessor : public FMeshPassProcessor
{
public:
    FSpDrawTranslucentSurfacesIntoGBufferMeshProcessor(
        const FScene* scene,
        const FSceneView* view,
        FMeshPassDrawListContext* draw_list_context,
        float opacity_threshold)
        : FMeshPassProcessor(EMeshPass::Num, scene, view->GetFeatureLevel(), view, draw_list_context)
    {
        opacity_threshold_ = opacity_threshold;

        // We write depth, so overlapping translucent surfaces are resolved in depth order, and translucent surfaces
        // behind opaque surfaces fail the depth test.
        render_state_.SetBlendState(TStaticBlendState<>::GetRHI());
        render_state_.SetDepthStencilState(TStaticDepthStencilState<true, CF_DepthNearOrEqual>::GetRHI());
    }

    // Walk the material's fallback chain until we find a material whose shaders are available, see FSpOverwriteSceneColorWithMeshProxyIdsMeshProcessor::addMeshBatch(...)
    // in SpCore/SpProxyIdRenderer.cpp. If a material falls back to a material that isn't translucent, e.g., the default
    // surface material while its shaders are compiling, then the base pass draws it with that material too, so there is
    // nothing for us to draw. The chain ends with the default surface material, which isn't translucent, so we always
    // return before reaching the end of the chain.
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
        FMaterialShaderTypes shader_types;
        shader_types.AddShaderType<FSpDrawTranslucentSurfacesIntoGBufferVS>();
        shader_types.AddShaderType<FSpDrawTranslucentSurfacesIntoGBufferPS>();
        FMaterialShaders shaders;
        if (!material.TryGetShaders(shader_types, mesh_batch.VertexFactory->GetType(), shaders)) {
            return false;
        }

        TMeshProcessorShaders<FSpDrawTranslucentSurfacesIntoGBufferVS, FSpDrawTranslucentSurfacesIntoGBufferPS> pass_shaders;
        shaders.TryGetVertexShader(pass_shaders.VertexShader);
        shaders.TryGetPixelShader(pass_shaders.PixelShader);

        FSpDrawTranslucentSurfacesIntoGBufferShaderElementData shader_element_data;
        shader_element_data.InitializeMeshMaterialData(ViewIfDynamicMeshCommand, primitive_scene_proxy, mesh_batch, static_mesh_id, false);
        shader_element_data.opacity_threshold_ = opacity_threshold_;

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

    float opacity_threshold_ = 0.0f;
    FMeshPassProcessorRenderState render_state_;
};

// See FSpOverwriteSceneColorWithMeshProxyIdsPassParameters in SpCore/SpProxyIdRenderer.cpp.
BEGIN_SHADER_PARAMETER_STRUCT(FSpDrawTranslucentSurfacesIntoGBufferPassParameters, )
    SHADER_PARAMETER_STRUCT_INCLUDE(FViewShaderParameters, View)
    SHADER_PARAMETER_RDG_UNIFORM_BUFFER(FSceneUniformParameters, Scene)
    SHADER_PARAMETER_STRUCT_INCLUDE(FInstanceCullingDrawParams, InstanceCullingDrawParams)
    RENDER_TARGET_BINDING_SLOTS()
END_SHADER_PARAMETER_STRUCT()

//
// SPEAR lighting-only GBuffer override
//

class FSpOverwriteGBufferMaterialsWithLightingOnlyMaterialPS : public FGlobalShader
{
public:
    DECLARE_GLOBAL_SHADER(FSpOverwriteGBufferMaterialsWithLightingOnlyMaterialPS);
    SHADER_USE_PARAMETER_STRUCT(FSpOverwriteGBufferMaterialsWithLightingOnlyMaterialPS, FGlobalShader);

    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_REF(FViewUniformShaderParameters, View)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float4>, SpOriginalGBufferB)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float4>, SpOriginalGBufferC)
        SHADER_PARAMETER(uint32, SpKeepMaterialAO)
        RENDER_TARGET_BINDING_SLOTS()
    END_SHADER_PARAMETER_STRUCT()
};
IMPLEMENT_GLOBAL_SHADER(FSpOverwriteGBufferMaterialsWithLightingOnlyMaterialPS, "/Plugin/SpCore/SpOverwriteGBufferMaterialsWithLightingOnlyMaterial.usf", "MainPS", SF_Pixel);

//
// SpLightingOnlyRenderer
//

void SpLightingOnlyRenderer::updateSpLightingOnlyRenderState_RenderThread(
    FRHICommandListBase& rhi_command_list,
    SpLightingOnlyRenderState& sp_lighting_only_render_state,
    const FSpLightingOnlyRenderSettings& sp_lighting_only_render_settings)
{
    sp_lighting_only_render_state.sp_lighting_only_render_settings_ = sp_lighting_only_render_settings;
}

void SpLightingOnlyRenderer::postRenderBasePassDeferred_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpLightingOnlyRenderState& sp_lighting_only_render_state)
{
    const FSpLightingOnlyRenderSettings& sp_lighting_only_render_settings = sp_lighting_only_render_state.sp_lighting_only_render_settings_;

    // Overwrite the stored hair tangents of opaque and masked hair surfaces in the GBuffer with vertex normals.
    overwriteGBufferHairNormalsWithVertexNormals_RenderThread(graph_builder, view);

    // Draw translucent surfaces into the GBuffer and scene depth as opaque lit surfaces.
    drawTranslucentSurfacesIntoGBuffer_RenderThread(graph_builder, view, sp_lighting_only_render_settings);

    // Overwrite the stored base color, material AO, specular value, and shading model in the GBuffer.
    overwriteGBufferMaterialsWithLightingOnlyMaterial_RenderThread(graph_builder, view, sp_lighting_only_render_settings);
}

void SpLightingOnlyRenderer::overwriteGBufferHairNormalsWithVertexNormals_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view)
{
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

    // See drawTranslucentSurfacesIntoGBuffer_RenderThread(...). Must match the outputs of MainPS(...) in SpCore/Shaders/SpOverwriteGBufferHairNormalsWithVertexNormals.usf.
    FSpOverwriteGBufferHairNormalsWithVertexNormalsPassParameters* parameters = graph_builder.AllocParameters<FSpOverwriteGBufferHairNormalsWithVertexNormalsPassParameters>();

    parameters->View.View                  = view_info.ViewUniformBuffer;
    parameters->View.InstancedView         = view_info.GetInstancedViewUniformBuffer();
    parameters->Scene                      = GetSceneUniformBufferRef(graph_builder, view_info);
    parameters->RenderTargets[0]           = FRenderTargetBinding(scene_textures.GBufferA, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_textures.Depth.Target, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthRead_StencilNop);
    SP_ASSERT(parameters->Scene);

    // We draw the mesh batches that Unreal's renderer drew in its base pass for this view, see drawTranslucentSurfacesIntoGBuffer_RenderThread(...).
    // We skip primitives that don't have any materials that use the hair shading model, and FSpOverwriteGBufferHairNormalsWithVertexNormalsMeshProcessor::AddMeshBatch(...)
    // ignores the remaining mesh batches whose materials aren't opaque or masked, or don't use the hair shading model. AddSimpleMeshPass(...)
    // calls our lambda immediately, so it's safe to capture by reference.
    AddSimpleMeshPass(
        graph_builder, parameters, scene, view_info, nullptr, RDG_EVENT_NAME("SpOverwriteGBufferHairNormalsWithVertexNormals"), view_info.ViewRect,
        [&view_info, scene](FDynamicPassMeshDrawListContext* draw_list_context) -> void {
            FSpOverwriteGBufferHairNormalsWithVertexNormalsMeshProcessor mesh_processor(scene, &view_info, draw_list_context);

            for (FSceneSetBitIterator itr(view_info.PrimitiveVisibilityMap); itr; ++itr) {
                int32_t primitive_index = itr.GetIndex();
                if (!(view_info.PrimitiveViewRelevanceMap[primitive_index].ShadingModelMask & (1 << MSM_Hair))) {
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
        });
}

void SpLightingOnlyRenderer::drawTranslucentSurfacesIntoGBuffer_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FSpLightingOnlyRenderSettings& sp_lighting_only_render_settings)
{
    float opacity_threshold = sp_lighting_only_render_settings.TranslucentOpacityThreshold;
    SP_ASSERT(opacity_threshold >= 0.0f && opacity_threshold <= 1.0f);

    // We assume the legacy GBuffer layout, see SpCore/Shaders/SpDrawTranslucentSurfacesIntoGBuffer.usf.
    SP_ASSERT(!Substrate::IsSubstrateEnabled());

    // The visibility maps and dynamic mesh elements are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    SP_ASSERT(view_info.Family);
    SP_ASSERT(view_info.Family->Scene);

    SP_ASSERT(!view_info.Family->EngineShowFlags.Translucency);

    const FScene* scene = view_info.Family->Scene->GetRenderScene();
    SP_ASSERT(scene);

    const FSceneTextures& scene_textures = view_info.GetSceneTextures();
    SP_ASSERT(scene_textures.Color.Target);
    SP_ASSERT(scene_textures.Depth.Target);
    SP_ASSERT(scene_textures.GBufferA);
    SP_ASSERT(scene_textures.GBufferB);
    SP_ASSERT(scene_textures.GBufferC);
    SP_ASSERT(scene_textures.Depth.Target->Desc.NumSamples == 1);

    // FViewInfo::GetShaderParameters() isn't exported from the Renderer module, so we fill in FViewShaderParameters
    // ourselves, see SpProxyIdRenderer::overwriteSceneColorWithHairCardAndMeshProxyIds_RenderThread(...) in SpCore/SpProxyIdRenderer.cpp.
    // Must match the outputs of MainPS(...) in SpCore/Shaders/SpDrawTranslucentSurfacesIntoGBuffer.usf.
    FSpDrawTranslucentSurfacesIntoGBufferPassParameters* parameters = graph_builder.AllocParameters<FSpDrawTranslucentSurfacesIntoGBufferPassParameters>();

    parameters->View.View                  = view_info.ViewUniformBuffer;
    parameters->View.InstancedView         = view_info.GetInstancedViewUniformBuffer();
    parameters->Scene                      = GetSceneUniformBufferRef(graph_builder, view_info);
    parameters->RenderTargets[0]           = FRenderTargetBinding(scene_textures.Color.Target, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets[1]           = FRenderTargetBinding(scene_textures.GBufferA, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets[2]           = FRenderTargetBinding(scene_textures.GBufferB, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets[3]           = FRenderTargetBinding(scene_textures.GBufferC, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_textures.Depth.Target, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthWrite_StencilNop);
    SP_ASSERT(parameters->Scene);

    // We draw the translucent mesh batches that Unreal's renderer would have drawn in its translucency pass for this
    // view, i.e., the static mesh batches whose bits are set in StaticMeshVisibilityMap, and the dynamic mesh elements
    // that are rendered in the main pass, see SpProxyIdRenderer::overwriteSceneColorWithShowOnlyMeshProxyIds_RenderThread(...)
    // in SpCore/SpProxyIdRenderer.cpp. Disabling the Translucency show flag doesn't affect visibility, so these mesh
    // batches are still visible. FSpDrawTranslucentSurfacesIntoGBufferMeshProcessor::AddMeshBatch(...) ignores mesh
    // batches that aren't translucent. AddSimpleMeshPass(...) calls our lambda immediately, so it's safe to capture by
    // reference.
    AddSimpleMeshPass(
        graph_builder, parameters, scene, view_info, nullptr, RDG_EVENT_NAME("SpDrawTranslucentSurfacesIntoGBuffer"), view_info.ViewRect,
        [&view_info, scene, opacity_threshold](FDynamicPassMeshDrawListContext* draw_list_context) -> void {
            FSpDrawTranslucentSurfacesIntoGBufferMeshProcessor mesh_processor(scene, &view_info, draw_list_context, opacity_threshold);

            for (FSceneSetBitIterator itr(view_info.PrimitiveVisibilityMap); itr; ++itr) {
                int32_t primitive_index = itr.GetIndex();
                if (!view_info.PrimitiveViewRelevanceMap[primitive_index].HasTranslucency()) {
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
        });
}

void SpLightingOnlyRenderer::overwriteGBufferMaterialsWithLightingOnlyMaterial_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FSpLightingOnlyRenderSettings& sp_lighting_only_render_settings)
{
    bool keep_material_ao = sp_lighting_only_render_settings.bKeepMaterialAO;

    // We assume the legacy GBuffer layout, see SpCore/Shaders/SpOverwriteGBufferMaterialsWithLightingOnlyMaterial.usf.
    SP_ASSERT(!Substrate::IsSubstrateEnabled());

    // The scene textures are only available on FViewInfo, which is a renderer-private type.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    const FSceneTextures& scene_textures = view_info.GetSceneTextures();
    SP_ASSERT(scene_textures.GBufferB);
    SP_ASSERT(scene_textures.GBufferC);

    // We can't read from the GBuffer while rendering to it, so we read from copies instead.
    FRDGTextureDesc original_gbuffer_b_desc = FRDGTextureDesc::Create2D(scene_textures.GBufferB->Desc.Extent, scene_textures.GBufferB->Desc.Format, FClearValueBinding::None, TexCreate_ShaderResource);
    FRDGTextureRef original_gbuffer_b = graph_builder.CreateTexture(original_gbuffer_b_desc, TEXT("SpOriginalGBufferB"));
    AddCopyTexturePass(graph_builder, scene_textures.GBufferB, original_gbuffer_b);

    FRDGTextureDesc original_gbuffer_c_desc = FRDGTextureDesc::Create2D(scene_textures.GBufferC->Desc.Extent, scene_textures.GBufferC->Desc.Format, FClearValueBinding::None, TexCreate_ShaderResource);
    FRDGTextureRef original_gbuffer_c = graph_builder.CreateTexture(original_gbuffer_c_desc, TEXT("SpOriginalGBufferC"));
    AddCopyTexturePass(graph_builder, scene_textures.GBufferC, original_gbuffer_c);

    FSpOverwriteGBufferMaterialsWithLightingOnlyMaterialPS::FParameters* parameters = graph_builder.AllocParameters<FSpOverwriteGBufferMaterialsWithLightingOnlyMaterialPS::FParameters>();

    parameters->View               = view.ViewUniformBuffer;
    parameters->SpOriginalGBufferB = original_gbuffer_b;
    parameters->SpOriginalGBufferC = original_gbuffer_c;
    parameters->SpKeepMaterialAO   = keep_material_ao;
    parameters->RenderTargets[0]   = FRenderTargetBinding(scene_textures.GBufferC, ERenderTargetLoadAction::ELoad);
    parameters->RenderTargets[1]   = FRenderTargetBinding(scene_textures.GBufferB, ERenderTargetLoadAction::ELoad);

    FGlobalShaderMap* global_shader_map = GetGlobalShaderMap(view.GetFeatureLevel());
    SP_ASSERT(global_shader_map);
    TShaderMapRef<FSpOverwriteGBufferMaterialsWithLightingOnlyMaterialPS> pixel_shader(global_shader_map);

    FPixelShaderUtils::AddFullscreenPass(graph_builder, global_shader_map, RDG_EVENT_NAME("SpOverwriteGBufferMaterialsWithLightingOnlyMaterial"), pixel_shader, parameters, view_info.ViewRect);
}

//
// ASpLightingOnlyRendererVisualizer
//

ASpLightingOnlyRendererVisualizer::ASpLightingOnlyRendererVisualizer()
{
    SP_LOG_CURRENT_FUNCTION();

    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.bTickEvenWhenPaused = true;
    PrimaryActorTick.TickGroup = ETickingGroup::TG_PrePhysics;
}

ASpLightingOnlyRendererVisualizer::~ASpLightingOnlyRendererVisualizer()
{
    SP_LOG_CURRENT_FUNCTION();
}

void ASpLightingOnlyRendererVisualizer::BeginDestroy()
{
    // In the editor, actors that haven't begun play don't get EndPlay(...) when they're deleted, so we might still be
    // initialized here. Our scene view extension's render-thread callbacks access this actor, so we must terminate it
    // before this actor is destroyed.
    Terminate();

    AActor::BeginDestroy();
}

void ASpLightingOnlyRendererVisualizer::BeginPlay()
{
    SP_LOG_CURRENT_FUNCTION();

    AActor::BeginPlay();

    // If bIsInitialized is true here, it means we're in the editor, the user called Initialize(), then the user pressed
    // play to initiate a PIE session. In this case, bIsInitialized is duplicated into the PIE world, but our scene view
    // extension is not, so we re-initialize in Tick(...), like ASpProxyComponentManager::BeginPlay() does.
    if (bIsInitialized) {
        request_reinitialize_ = true;
    }

    // From now on, assume we're not initialized until we have a chance to initialize in Tick(...)
    bIsInitialized = false;
}

void ASpLightingOnlyRendererVisualizer::EndPlay(const EEndPlayReason::Type end_play_reason)
{
    SP_LOG_CURRENT_FUNCTION();

    Terminate();
    AActor::EndPlay(end_play_reason);
}

void ASpLightingOnlyRendererVisualizer::Destroyed()
{
    SP_LOG_CURRENT_FUNCTION();

    // In the editor, deleting an actor that hasn't begun play calls Destroyed(), but not EndPlay(...), and BeginDestroy()
    // isn't called until the next garbage collection, so we would keep rendering the viewport until then. So we
    // terminate here, while our components are still registered.
    Terminate();
    AActor::Destroyed();
}

void ASpLightingOnlyRendererVisualizer::Tick(float delta_time)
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

    // Snapshot our UPROPERTYs every tick, so they can be adjusted interactively in the editor.

    FSpLightingOnlyRenderSettings sp_lighting_only_render_settings = LightingOnlyRenderSettings;

    ENQUEUE_RENDER_COMMAND(SpUpdateLightingOnlyRenderState)(
        [this, sp_lighting_only_render_settings](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            SP_ASSERT(dynamic_render_state_rt_.initialized_);
            SpLightingOnlyRenderer::updateSpLightingOnlyRenderState_RenderThread(rhi_command_list_immediate, dynamic_render_state_rt_.sp_lighting_only_render_state_, sp_lighting_only_render_settings);
        });
}

void ASpLightingOnlyRendererVisualizer::Initialize()
{
    if (IsInitialized()) {
        return;
    }

    UWorld* world = GetWorld();
    SP_ASSERT(world);
    SP_ASSERT(world->Scene);

    // Our render command executes before any of our scene view extension's render-thread callbacks.
    ENQUEUE_RENDER_COMMAND(SpInitializeDynamicRenderState)(
        [this](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            SP_ASSERT(!dynamic_render_state_rt_.initialized_);
            dynamic_render_state_rt_ = DynamicRenderState_RenderThread();
            dynamic_render_state_rt_.initialized_ = true;
        });

    scene_view_extension_ = FSceneViewExtensions::NewExtension<TSpSceneViewExtension<ViewportViewFilter, ASpLightingOnlyRendererVisualizer>>();
    scene_view_extension_->initialize(this, world->Scene); // handler, scene

    // If scene color doesn't have an alpha channel (e.g., r.SceneColorFormat=3), then subsurface profile pixels are lit
    // in a checkerboard pattern by default (r.SSS.Checkerboard=2), where every other pixel is expected to receive only
    // specular lighting (see AdjustBaseColorAndSpecularColorForSubsurfaceProfileLighting(...) in Engine/Shaders/Private/DeferredShadingCommon.ush).
    // But the diffuse override set by the LightingOnlyOverride show flag adds diffuse lighting to these pixels, and SubsurfaceRecombinePS(...)
    // in Engine/Shaders/Private/PostProcessSubsurface.usf adds this lighting back as specular, so subsurface profile
    // pixels are too bright. The editor's Lighting Only view mode doesn't have this problem, because it replaces all
    // materials with a default lit material (see the !EngineShowFlags.Materials case in Engine/Source/Runtime/Engine/Private/PrimitiveDrawingUtils.cpp),
    // but we want to render with the original materials like USpSceneCaptureComponent2D does. So we set
    // r.SSS.Checkerboard=0 while the visualizer is initialized, and restore the previous value when it is terminated.
    bool verbose = true;
    std::string tag = "";
    bool set_with_current_priority = true;
    scoped_console_variable_ = ScopedConsoleVariable("r.SSS.Checkerboard", 0, verbose, ECVF_SetByCode, tag, set_with_current_priority);

    initialized_ = true;
    bIsInitialized = true;
}

void ASpLightingOnlyRendererVisualizer::Terminate()
{
    if (!IsInitialized()) {
        return;
    }

    SP_ASSERT(scene_view_extension_);

    // Our scene view extension's render-thread callbacks access our render-thread state, so we need to flush before we
    // terminate it. We also reset our render-thread state before we flush, so it is guaranteed to be reset before we
    // return.

    ENQUEUE_RENDER_COMMAND(SpTerminateDynamicRenderState)(
        [this](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            SP_ASSERT(dynamic_render_state_rt_.initialized_);
            dynamic_render_state_rt_ = DynamicRenderState_RenderThread(); // also sets initialized_ to false
        });

    FlushRenderingCommands();

    scene_view_extension_->terminate();
    scene_view_extension_ = nullptr;

    scoped_console_variable_ = ScopedConsoleVariable(); // restores the console variable if we're the last ScopedConsoleVariable object for it

    initialized_ = false;
    bIsInitialized = false;
}

// TSpSceneViewExtension handler interface

void ASpLightingOnlyRendererVisualizer::setupView(FSceneViewFamily& view_family, FSceneView& view)
{
    // We set the view family's show flags here instead of in setupViewFamily(...), because Unreal calls SetupViewFamily(...)
    // before adding any views to the view family, so TSpSceneViewExtension can't tell if the view family contains our
    // views and doesn't forward the call. We also set the diffuse and specular overrides here, like USpSceneCaptureComponent2D::setupView(...)
    // does. The editor also sets them from the LightingOnlyOverride show flag after calling this function (see FEditorViewportClient::SetupViewForRendering(...)
    // in Engine/Source/Editor/UnrealEd/Private/EditorViewportClient.cpp), but setting them here means we don't depend
    // on the editor.
    view_family.EngineShowFlags.SetLightingOnlyOverride(true);
    view_family.EngineShowFlags.SetTranslucency(false);
    view.DiffuseOverrideParameter = FVector4f(GEngine->LightingOnlyBrightness.R, GEngine->LightingOnlyBrightness.G, GEngine->LightingOnlyBrightness.B, 0.0f);
    view.SpecularOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
}

void ASpLightingOnlyRendererVisualizer::postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets)
{
    SP_ASSERT(dynamic_render_state_rt_.initialized_);
    SpLightingOnlyRenderer::postRenderBasePassDeferred_RenderThread(graph_builder, view, dynamic_render_state_rt_.sp_lighting_only_render_state_);
}
