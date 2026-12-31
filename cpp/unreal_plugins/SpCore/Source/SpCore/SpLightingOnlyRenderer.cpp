//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpLightingOnlyRenderer.h"

#include <set>
#include <string>

#include <Engine/Engine.h>                 // GEngine
#include <Engine/EngineTypes.h>            // MSM_DefaultLit
#include <GlobalShader.h>                  // FGlobalShader, GetGlobalShaderMap, IMPLEMENT_GLOBAL_SHADER
#include <HAL/IConsoleManager.h>           // ECVF_SetByCode
#include <Math/Color.h>                    // FLinearColor
#include <Math/Vector4.h>                  // FVector4f
#include <PixelShaderUtils.h>              // FPixelShaderUtils
#include <RenderGraphBuilder.h>            // FRDGBuilder
#include <RenderGraphEvent.h>              // RDG_EVENT_NAME
#include <RenderGraphFwd.h>                // FRDGTextureRef
#include <RenderGraphUtils.h>              // AddCopyTexturePass
#include <RenderingThread.h>               // ENQUEUE_RENDER_COMMAND
#include <RenderUtils.h>                   // Substrate::IsSubstrateEnabled
#include <RHICommandList.h>                // FRHICommandListImmediate
#include <RHIDefinitions.h>                // ERenderTargetLoadAction, SF_Pixel, TexCreate_ShaderResource
#include <RHIResources.h>                  // FClearValueBinding, FRDGTextureDesc
#include <SceneTextures.h>                 // FSceneTextures
#include <SceneView.h>                     // FSceneView, FViewUniformShaderParameters
#include <ShaderParameterMacros.h>         // BEGIN_SHADER_PARAMETER_STRUCT, FRenderTargetBinding, RENDER_TARGET_BINDING_SLOTS
#include <ShaderParameterStruct.h>         // SHADER_USE_PARAMETER_STRUCT
#include <ShowFlags.h>                     // FEngineShowFlags

// private headers need custom include paths in SpModuleRules.Build.cs
#include <SceneRendering.h> // FViewInfo

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/ScopedConsoleVariable.h"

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
    sp_lighting_only_render_state.render_settings_ = sp_lighting_only_render_settings;

    // We draw translucent surfaces into the GBuffer as opaque default lit surfaces, with vertex normals instead of hair
    // tangents. We store 0 in scene color, so translucent pixels don't keep emissive or precomputed lighting from the
    // surface behind them. overwriteGBufferMaterialsWithLightingOnlyMaterial_RenderThread(...) overwrites the stored
    // base color of every pixel, so we don't write it. We don't resolve hair strands, see FSpLightingOnlyRenderSettings.
    FSpResolveToOpaqueRenderSettings sp_resolve_to_opaque_render_settings;
    static_cast<FSpResolveToOpaqueRenderSettingsBase&>(sp_resolve_to_opaque_render_settings) = sp_lighting_only_render_settings;

    // The deferred lighting passes read scene depth and GBufferA-C, and overwriteGBufferMaterialsWithLightingOnlyMaterial_RenderThread(...)
    // reads and writes GBufferB and GBufferC. GBufferD stores shading model specific data, which isn't used by the
    // default lit shading model.
    std::set<SpResolveToOpaqueBufferId> sp_resolve_to_opaque_output_buffers = {
        SpResolveToOpaqueBufferId::SceneDepth,
        SpResolveToOpaqueBufferId::GBufferA,
        SpResolveToOpaqueBufferId::GBufferB,
        SpResolveToOpaqueBufferId::GBufferC};

    SpResolveToOpaqueRenderer::updateSpResolveToOpaqueRenderState_RenderThread(
        rhi_command_list,
        sp_lighting_only_render_state.sp_resolve_to_opaque_render_state_,
        sp_resolve_to_opaque_render_settings,
        sp_resolve_to_opaque_output_buffers);

    SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state = sp_lighting_only_render_state.sp_resolve_to_opaque_render_state_;
    sp_resolve_to_opaque_render_state.overwrite_scene_color_                      = true;
    sp_resolve_to_opaque_render_state.scene_color_                                = FLinearColor::Transparent;
    sp_resolve_to_opaque_render_state.overwrite_shading_model_                    = true;
    sp_resolve_to_opaque_render_state.shading_model_                              = MSM_DefaultLit;
    sp_resolve_to_opaque_render_state.overwrite_hair_normals_with_vertex_normals_ = true;
    sp_resolve_to_opaque_render_state.write_base_color_                           = false;
}

void SpLightingOnlyRenderer::postRenderBasePassDeferred_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const SpLightingOnlyRenderState& sp_lighting_only_render_state)
{
    // The Translucency show flag must be disabled, so Unreal's renderer doesn't also draw translucent surfaces in its
    // translucency pass, see FSpLightingOnlyRenderSettings.
    SP_ASSERT(view.Family);
    SP_ASSERT(!view.Family->EngineShowFlags.Translucency);

    const SpResolveToOpaqueRenderState& sp_resolve_to_opaque_render_state = sp_lighting_only_render_state.sp_resolve_to_opaque_render_state_;

    // Overwrite the stored hair tangents of opaque and masked hair surfaces in the GBuffer with vertex normals.
    SpResolveToOpaqueRenderer::overwriteGBufferHairNormalsWithVertexNormals_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);

    // Draw translucent surfaces into the GBuffer and scene depth as opaque lit surfaces.
    SpResolveToOpaqueRenderer::resolveTranslucentSurfacesToOpaque_RenderThread(graph_builder, view, sp_resolve_to_opaque_render_state);

    // Overwrite the stored base color, material AO, specular value, and shading model in the GBuffer.
    overwriteGBufferMaterialsWithLightingOnlyMaterial_RenderThread(graph_builder, view, sp_lighting_only_render_state.render_settings_);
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

    LightingOnlyRenderSettings.TranslucentOpacityThreshold = 1.0f;
    LightingOnlyRenderSettings.bKeepMaterialAO = true;
}

ASpLightingOnlyRendererVisualizer::~ASpLightingOnlyRendererVisualizer()
{
    SP_LOG_CURRENT_FUNCTION();
}

void ASpLightingOnlyRendererVisualizer::BeginDestroy()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpRendererVisualizer::BeginDestroy();
}

void ASpLightingOnlyRendererVisualizer::BeginPlay()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpRendererVisualizer::BeginPlay();
}

void ASpLightingOnlyRendererVisualizer::EndPlay(const EEndPlayReason::Type end_play_reason)
{
    SP_LOG_CURRENT_FUNCTION();
    ASpRendererVisualizer::EndPlay(end_play_reason);
}

void ASpLightingOnlyRendererVisualizer::Destroyed()
{
    SP_LOG_CURRENT_FUNCTION();
    ASpRendererVisualizer::Destroyed();
}

void ASpLightingOnlyRendererVisualizer::terminateImpl()
{
    scoped_console_variable_ = ScopedConsoleVariable(); // restores the console variable if we're the last ScopedConsoleVariable object for it
}

void ASpLightingOnlyRendererVisualizer::updateRenderState()
{
    // If scene color doesn't have an alpha channel (e.g., r.SceneColorFormat=3), then subsurface profile pixels are lit
    // in a checkerboard pattern by default (r.SSS.Checkerboard=2), where every other pixel is expected to receive only
    // specular lighting (see AdjustBaseColorAndSpecularColorForSubsurfaceProfileLighting(...) in Engine/Shaders/Private/DeferredShadingCommon.ush).
    // But the diffuse override set by the LightingOnlyOverride show flag adds diffuse lighting to these pixels, and SubsurfaceRecombinePS(...)
    // in Engine/Shaders/Private/PostProcessSubsurface.usf adds this lighting back as specular, so subsurface profile
    // pixels are too bright. The editor's Lighting Only view mode doesn't have this problem, because it replaces all
    // materials with a default lit material (see the !EngineShowFlags.Materials case in Engine/Source/Runtime/Engine/Private/PrimitiveDrawingUtils.cpp),
    // but we want to render with the original materials like USpSceneCaptureComponent2D does. So we set
    // r.SSS.Checkerboard=0 while the visualizer is initialized and bEnableSpRendering is set, and restore the previous
    // value when it is terminated or bEnableSpRendering is set to false, so Unreal's renderer is unmodified for
    // comparison.
    if (bEnableSpRendering && scoped_console_variable_.getName().empty()) {
        bool verbose = true;
        std::string tag = "";
        bool set_with_current_priority = true;
        scoped_console_variable_ = ScopedConsoleVariable("r.SSS.Checkerboard", 0, verbose, ECVF_SetByCode, tag, set_with_current_priority);
    } else if (!bEnableSpRendering && !scoped_console_variable_.getName().empty()) {
        scoped_console_variable_ = ScopedConsoleVariable(); // restores the console variable if we're the last ScopedConsoleVariable object for it
    }

    // Snapshot our UPROPERTYs every tick, so they can be adjusted interactively in the editor.

    FSpLightingOnlyRenderSettings sp_lighting_only_render_settings = LightingOnlyRenderSettings;

    ENQUEUE_RENDER_COMMAND(SpUpdateLightingOnlyRenderState)(
        [this, sp_lighting_only_render_settings](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
            SpLightingOnlyRenderer::updateSpLightingOnlyRenderState_RenderThread(rhi_command_list_immediate, sp_lighting_only_render_state_rt_, sp_lighting_only_render_settings);
        });
}

void ASpLightingOnlyRendererVisualizer::resetRenderState_RenderThread()
{
    sp_lighting_only_render_state_rt_ = SpLightingOnlyRenderState();
}

void ASpLightingOnlyRendererVisualizer::setupViewImpl(FSceneViewFamily& view_family, FSceneView& view)
{
    // We set the view family's show flags here instead of in setupViewFamily(...), because Unreal calls SetupViewFamily(...)
    // before adding any views to the view family, so TSpSceneViewExtension can't tell if the view family contains our
    // views and doesn't forward the call. We also set the diffuse and specular overrides here, like USpSceneCaptureComponent2D::setupView(...)
    // does. The editor also sets them from the LightingOnlyOverride show flag after calling this function (see FEditorViewportClient::SetupViewForRendering(...)
    // in Engine/Source/Editor/UnrealEd/Private/EditorViewportClient.cpp), but setting them here means we don't depend
    // on the editor. If SPEAR rendering is disabled, we also disable the Materials show flag like the editor's Lighting Only
    // view mode does (see ApplyViewMode(...) in Engine/Source/Runtime/Engine/Private/ShowFlags.cpp), so Unreal replaces every
    // lit opaque and masked material with an opaque default material, and doesn't render lit translucent materials (see
    // ApplyViewModeOverrides(...) in Engine/Source/Runtime/Engine/Private/PrimitiveDrawingUtils.cpp).
    view_family.EngineShowFlags.SetLightingOnlyOverride(true);
    if (bEnableSpRendering) {
        view_family.EngineShowFlags.SetTranslucency(false);
    } else {
        view_family.EngineShowFlags.SetMaterials(false);
    }
    view.DiffuseOverrideParameter = FVector4f(GEngine->LightingOnlyBrightness.R, GEngine->LightingOnlyBrightness.G, GEngine->LightingOnlyBrightness.B, 0.0f);
    view.SpecularOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
}

void ASpLightingOnlyRendererVisualizer::postRenderBasePassDeferredImpl_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets)
{
    SpLightingOnlyRenderer::postRenderBasePassDeferred_RenderThread(graph_builder, view, sp_lighting_only_render_state_rt_);
}
