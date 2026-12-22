//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/ProxyRenderer.h"

#include <stdint.h> // uint32_t

#include <map>
#include <vector>

#include <Camera/CameraTypes.h>               // ECameraProjectionMode
#include <CanvasTypes.h>                      // FCanvas
#include <CommonRenderResources.h>            // GFilterVertexDeclaration
#include <Components/PrimitiveComponent.h>
#include <Components/SceneCaptureComponent.h> // ESceneCapturePrimitiveRenderMode
#include <Components/SceneCaptureComponent2D.h>
#include <CoreGlobals.h>                      // GFrameCounter, GNearClippingPlane
#include <Engine/TextureRenderTarget2D.h>
#include <Engine/World.h>                     // UWorld
#include <EngineDefines.h>                    // UE_FLOAT_HUGE_DISTANCE
#include <EngineModule.h>                     // GetRendererModule
#include <GameFramework/Actor.h>
#include <GameFramework/WorldSettings.h>
#include <GlobalShader.h>                     // FGlobalShaderPermutationParameters, IMPLEMENT_GLOBAL_SHADER
#include <HairStrandsInterface.h>             // EHairStrandsShaderType, IsHairStrandsSupported
#include <LegacyScreenPercentageDriver.h>
#include <MaterialShared.h>                   // FMaterial, FMaterialShaders, FMaterialShaderTypes, IsTranslucentBlendMode
#include <Materials/MaterialRenderProxy.h>    // FMaterialRenderProxy
#include <Math/Color.h>                       // FLinearColor
#include <Math/IntPoint.h>                    // FIntPoint
#include <Math/IntRect.h>                     // FIntRect
#include <Math/Matrix.h>                      // FMatrix
#include <Math/OrthoMatrix.h>                 // FReversedZOrthoMatrix
#include <Math/PerspectiveMatrix.h>           // FReversedZPerspectiveMatrix
#include <Math/Plane.h>                       // FPlane
#include <Math/Transform.h>                   // FTransform
#include <Math/UnrealMathUtility.h>           // FMath
#include <Math/Vector.h>                      // FVector
#include <Math/Vector2D.h>                    // FVector2f
#include <MeshBatch.h>                        // FMeshBatch, FMeshBatchAndRelevance
#include <MeshMaterialShader.h>               // FMeshMaterialShader, FMeshMaterialShaderElementData, FMeshMaterialShaderPermutationParameters
#include <MeshPassProcessor.h>                // FMeshPassProcessor, FMeshPassProcessorRenderState, TMeshProcessorShaders
#include <MeshPassProcessor.inl>              // FMeshPassProcessor::BuildMeshDrawCommands
#include <PipelineStateCache.h>               // SetGraphicsPipelineState
#include <PostProcess/PostProcessInputs.h>    // FPostProcessingInputs
#include <PrimitiveSceneProxy.h>              // FPrimitiveSceneProxy
#include <RenderGraphBuilder.h>               // FRDGBuilder
#include <RenderGraphDefinitions.h>           // ERDGPassFlags
#include <RenderGraphEvent.h>                 // RDG_EVENT_NAME
#include <RenderGraphUtils.h>                 // AddCopyTexturePass, CreateStructuredBuffer
#include <RenderingThread.h>                  // ENQUEUE_RENDER_COMMAND
#include <RHICommandList.h>                   // ERHIAccess, FRHICommandList, FRHICommandListImmediate, FRHITransitionInfo
#include <RHIDefinitions.h>                   // CF_Always, ERenderTargetLoadAction, ERHIZBuffer, PT_RectList, PT_TriangleList
#include <RHIResources.h>                     // FGraphicsPipelineStateInitializer
#include <RHIStaticStates.h>                  // TStaticBlendState, TStaticDepthStencilState, TStaticRasterizerState
#include <SceneInterface.h>
#include <SceneTexturesConfig.h>              // FSceneTextureUniformParameters
#include <SceneView.h>                        // FSceneView, FSceneViewFamily, FSceneViewFamilyContext, FSceneViewInitOptions, FViewUniformShaderParameters
#include <ShaderCore.h>                       // FShaderCompilerEnvironment
#include <ShaderParameterMacros.h>            // BEGIN_SHADER_PARAMETER_STRUCT, FRenderTargetBinding, FRenderTargetBindingSlots, RDG_BUFFER_ACCESS, RENDER_TARGET_BINDING_SLOTS
#include <ShaderParameterStruct.h>            // SetShaderParameters, SHADER_USE_PARAMETER_STRUCT
#include <ShaderPermutation.h>                // SHADER_PERMUTATION_BOOL, TShaderPermutationDomain
#include <ShowFlags.h>                        // FEngineShowFlags
#include <SimpleMeshDrawCommandPass.h>        // AddSimpleMeshPass, FDynamicPassMeshDrawListContext, FInstanceCullingDrawParams
#include <Templates/Casts.h>
#include <TextureResource.h>                  // FTextureRenderTargetResource

// private headers need custom include paths in SpModuleRules.Build.cs
#include <HairStrands/HairStrandsData.h> // FHairStrandsTiles, FHairStrandsViewData, FHairStrandsVisibilityData
#include <SceneRendering.h>              // FViewInfo

#include "SpCore/Assert.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"

//
// hit proxy rendering
//

#if WITH_EDITOR // defined in an auto-generated header
    void ProxyRenderer::renderHitProxies(
        USceneCaptureComponent2D* scene_capture_component,
        FSceneInterface* scene)
    {
        // A regular scene capture can't render hit proxies, because it always calls FSceneRenderer::Render(...), even
        // when the HitProxies show flag is enabled (see UpdateSceneCaptureContentDeferred_RenderThread(...) in
        // Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp). The engine only calls
        // FSceneRenderer::RenderHitProxies(...) when a view family with the HitProxies show flag enabled is rendered
        // via FRendererModule::BeginRenderingViewFamily(...), e.g., when the editor viewport renders its hit proxies
        // (see RenderViewFamilies_RenderThread(...) in Engine/Source/Runtime/Renderer/Private/SceneRendering.cpp). So
        // we construct our own view family and render it that way.
        //
        // We construct our view family by mimicking FScene::UpdateSceneCaptureContents(...), CreateSceneRendererForSceneCapture(...),
        // and SetupViewFamilyForSceneCapture(...) in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp, and
        // Movie Render Queue's object ID pass, which also renders hit proxies (see UMoviePipelineObjectIdRenderPass::GetViewShowFlags(...)
        // and UMoviePipelineObjectIdRenderPass::RenderSample_GameThreadImpl(...) in Engine/Plugins/MovieScene/MoviePipelineMaskRenderPass/Source/MoviePipelineMaskRenderPass/Private/MoviePipelineObjectIdPass.cpp).

        // The hit proxy pass clears to white (see DoRenderHitProxies(...) in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp),
        // and writes each hit proxy ID as a BGRA color (see FHitProxyId::GetColor() in Engine/Source/Runtime/Engine/Private/HitProxies.cpp),
        // so background pixels decode to INDEX_NONE, which can be distinguished from every hit proxy ID. Translucent
        // primitives are included according to the global "Allow Select Translucent" editor setting (see USpSceneCaptureComponent2D::Initialize()).

        SP_ASSERT(scene_capture_component);
        SP_ASSERT(scene_capture_component->TextureTarget);
        SP_ASSERT(scene);

        // The hit proxy pass doesn't update any groom geometry, and instead reuses the groom geometry that was most
        // recently computed by a regular render (see HairStrands::DrawHitProxies(...) in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsVisibility.cpp).
        // Groom components swap their current and previous geometry buffers when they tick, so if there is no regular
        // render between the most recent swap and our hit proxy pass, the hit proxy pass will render stale groom
        // geometry (see UGroomComponent::TickComponent(...) in Engine/Plugins/Runtime/HairStrands/Source/HairStrandsCore/Private/GroomComponent.cpp).
        // So we render a regular scene capture with the same view immediately before our hit proxy pass, which also
        // ensures that groom LODs are selected for our view. Both renders are enqueued from the game thread without
        // any game thread work in between, so no swaps can happen between them. The hit proxy pass overwrites the
        // render target, so the regular scene capture output is discarded.

        // We must disable the HitProxies show flag for the regular scene capture. Otherwise, Unreal crashes when there
        // are grooms in the scene. This is because, when the HitProxies show flag is enabled, Unreal skips some groom
        // setup work (see FSceneRenderer::PreVisibilityFrameSetup(...) in Engine/Source/Runtime/Renderer/Private/SceneVisibility.cpp),
        // but then still renders the grooms later in the frame, which relies on the skipped setup work (see
        // RunHairStrandsInterpolation_Strands(...) in Engine/Plugins/Runtime/HairStrands/Source/HairStrandsCore/Private/GroomManager.cpp).
        // UpdateSceneCaptureContents(...) copies the show flags before returning, so we can re-enable the HitProxies
        // show flag immediately afterwards. We call the base class implementation explicitly, because derived classes
        // might override UpdateSceneCaptureContents(...) to call this function.

        scene_capture_component->ShowFlags.SetHitProxies(false);
        scene_capture_component->USceneCaptureComponent2D::UpdateSceneCaptureContents(scene);
        scene_capture_component->ShowFlags.SetHitProxies(true);

        UWorld* world = scene->GetWorld();
        SP_ASSERT(world);

        FTextureRenderTargetResource* texture_render_target_resource = scene_capture_component->TextureTarget->GameThread_GetRenderTargetResource();
        SP_ASSERT(texture_render_target_resource);

        FIntPoint capture_size = FIntPoint(scene_capture_component->TextureTarget->GetSurfaceWidth(), scene_capture_component->TextureTarget->GetSurfaceHeight());

        // view family

        FEngineShowFlags engine_show_flags = scene_capture_component->ShowFlags;
        engine_show_flags.DisableAdvancedFeatures();
        engine_show_flags.SetPostProcessing(false);
        engine_show_flags.SetPostProcessMaterial(false);
        engine_show_flags.SetScreenPercentage(false); // screen percentage scaling would mix IDs when downsampling
        engine_show_flags.SetHitProxies(true);

        FSceneViewFamilyContext view_family(FSceneViewFamily::ConstructionValues(texture_render_target_resource, scene, engine_show_flags).SetRealtimeUpdate(true));
        view_family.FrameNumber  = scene->GetFrameNumber();
        view_family.FrameCounter = GFrameCounter;

        // view matrices

        FTransform transform  = scene_capture_component->GetComponentToWorld();
        FVector view_location = transform.GetTranslation();

        // remove the translation and scale from the transform because we only need the rotation
        transform.SetTranslation(FVector::ZeroVector);
        transform.SetScale3D(FVector::OneVector);

        // swap axes so that x=z, y=x, z=y (Unreal coordinate space) so that z is up
        FMatrix view_rotation_matrix = transform.ToInverseMatrixWithScale() * FMatrix(
            FPlane(0.0, 0.0, 1.0, 0.0),
            FPlane(1.0, 0.0, 0.0, 0.0),
            FPlane(0.0, 1.0, 0.0, 0.0),
            FPlane(0.0, 0.0, 0.0, 1.0));

        FMatrix projection_matrix;
        if (scene_capture_component->bUseCustomProjectionMatrix) {
            projection_matrix = scene_capture_component->CustomProjectionMatrix;
        } else if (scene_capture_component->ProjectionType == ECameraProjectionMode::Orthographic) {
            SP_ASSERT(static_cast<bool>(ERHIZBuffer::IsInverted));

            // mimic BuildOrthoMatrix(...) in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp, orthographic
            // tiling is not supported (see USpSceneCaptureComponent2D::Initialize())
            float x_axis_multiplier = 1.0f;
            float y_axis_multiplier = capture_size.X/static_cast<float>(capture_size.Y);
            float ortho_width       = scene_capture_component->OrthoWidth/2.0f;
            float ortho_height      = scene_capture_component->OrthoWidth/2.0f*x_axis_multiplier/y_axis_multiplier;
            float near_plane        = 0.0f;
            float far_plane         = UE_FLOAT_HUGE_DISTANCE/4.0f;
            float z_scale           = 1.0f/(far_plane - near_plane);
            float z_offset          = -near_plane;
            projection_matrix       = FReversedZOrthoMatrix(ortho_width, ortho_height, z_scale, z_offset);
        } else {
            SP_ASSERT(static_cast<bool>(ERHIZBuffer::IsInverted));

            float unscaled_fov = scene_capture_component->FOVAngle*static_cast<float>(PI)/360.0f;
            float fov          = FMath::Atan((1.0f + scene_capture_component->Overscan)*FMath::Tan(unscaled_fov));

            float near_clipping_plane = GNearClippingPlane;
            if (scene_capture_component->bOverride_CustomNearClippingPlane) {
                near_clipping_plane = scene_capture_component->CustomNearClippingPlane;
            }

            float x_axis_multiplier = 1.0f;
            float y_axis_multiplier = capture_size.X/static_cast<float>(capture_size.Y);
            projection_matrix       = FReversedZPerspectiveMatrix(fov, fov, x_axis_multiplier, y_axis_multiplier, near_clipping_plane, near_clipping_plane);
        }

        // view

        FSceneViewInitOptions view_init_options;
        view_init_options.SetViewRectangle(FIntRect(0, 0, capture_size.X, capture_size.Y));
        view_init_options.ViewFamily                       = &view_family;
        view_init_options.ViewActor                        = scene_capture_component->GetViewOwner();
        view_init_options.ViewOrigin                       = view_location;
        view_init_options.ViewRotationMatrix               = view_rotation_matrix;
        view_init_options.ProjectionMatrix                 = projection_matrix;
        view_init_options.BackgroundColor                  = FLinearColor::Black;
        view_init_options.OverrideFarClippingPlaneDistance = scene_capture_component->MaxViewDistanceOverride;
        view_init_options.FOV                              = scene_capture_component->FOVAngle;
        view_init_options.DesiredFOV                       = scene_capture_component->FOVAngle;
        view_init_options.bIsSceneCapture                  = true;
        view_init_options.SceneViewStateInterface          = scene_capture_component->GetViewState(0);
        view_init_options.LODDistanceFactor                = FMath::Clamp(scene_capture_component->LODDistanceFactor, 0.01f, 100.0f);

        if (world->GetWorldSettings()) {
            view_init_options.WorldToMetersScale = world->GetWorldSettings()->WorldToMeters;
        }

        FSceneView* view = new FSceneView(view_init_options); // owned by view_family
        SP_ASSERT(view);

        // mimic GetShowOnlyAndHiddenComponents(...) in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp

        for (auto& component : scene_capture_component->HiddenComponents) {
            UPrimitiveComponent* primitive_component = component.Get(); // nullptr if the component was destroyed
            if (primitive_component) {
                view->HiddenPrimitives.Add(primitive_component->GetPrimitiveSceneId());
            }
        }

        for (auto actor : scene_capture_component->HiddenActors) {
            if (actor) {
                for (auto component : actor->GetComponents()) {
                    UPrimitiveComponent* primitive_component = Cast<UPrimitiveComponent>(component);
                    if (primitive_component) {
                        view->HiddenPrimitives.Add(primitive_component->GetPrimitiveSceneId());
                    }
                }
            }
        }

        if (scene_capture_component->PrimitiveRenderMode == ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList) {
            view->ShowOnlyPrimitives.Emplace();

            for (auto& component : scene_capture_component->ShowOnlyComponents) {
                UPrimitiveComponent* primitive_component = component.Get(); // nullptr if the component was destroyed
                if (primitive_component) {
                    view->ShowOnlyPrimitives->Add(primitive_component->GetPrimitiveSceneId());
                }
            }

            for (auto actor : scene_capture_component->ShowOnlyActors) {
                if (actor) {
                    for (auto component : actor->GetComponents()) {
                        UPrimitiveComponent* primitive_component = Cast<UPrimitiveComponent>(component);
                        if (primitive_component) {
                            view->ShowOnlyPrimitives->Add(primitive_component->GetPrimitiveSceneId());
                        }
                    }
                }
            }
        }

        view_family.Views.Add(view);

        view->StartFinalPostprocessSettings(view_location);
        view->EndFinalPostprocessSettings(view_init_options);

        view_family.SetScreenPercentageInterface(new FLegacyScreenPercentageDriver(view_family, 1.0f)); // owned by view_family, GlobalResolutionFraction=1.0f

        // render

        FCanvas canvas(texture_render_target_resource, nullptr, world, world->GetFeatureLevel(), FCanvas::CDM_DeferDrawing, 1.0f); // HitProxyConsumer=nullptr, DPIScale=1.0f
        GetRendererModule().BeginRenderingViewFamily(&canvas, &view_family);

        // Our readback code expects the render target to be in the same state that a scene capture leaves it in.
        ENQUEUE_RENDER_COMMAND(SpTransitionHitProxyRenderTarget)(
            [texture_render_target_resource](FRHICommandListImmediate& rhi_command_list) -> void {
                rhi_command_list.Transition(FRHITransitionInfo(texture_render_target_resource->GetRenderTargetTexture(), ERHIAccess::Unknown, ERHIAccess::SRVMask));
            });
    }
#endif

//
// SPEAR proxy ID rendering for hair strands
//

// Proxy IDs are 24-bit, so this value can't be a proxy ID. Must match SpHairStrandsAsProxyIds.usf.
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
class FSpHairStrandsAsProxyIdsPS : public FGlobalShader
{
public:
    DECLARE_GLOBAL_SHADER(FSpHairStrandsAsProxyIdsPS);
    SHADER_USE_PARAMETER_STRUCT(FSpHairStrandsAsProxyIdsPS, FGlobalShader);

    class FUseCoverageThreshold : SHADER_PERMUTATION_BOOL("SP_HAIR_PROXY_IDS_USE_COVERAGE_THRESHOLD");
    using FPermutationDomain = TShaderPermutationDomain<FUseCoverageThreshold>;

    BEGIN_SHADER_PARAMETER_STRUCT(FParameters, )
        SHADER_PARAMETER_STRUCT_INCLUDE(FSpHairTilePassVS::FParameters, TileData)
        SHADER_PARAMETER_STRUCT_REF(FViewUniformShaderParameters, View)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<uint>, NodeIndex)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<FPackedHairVis>, NodeVisData)
        SHADER_PARAMETER_RDG_BUFFER_SRV(StructuredBuffer<uint>, ProxyIds)
        SHADER_PARAMETER(float, CoverageThreshold)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float>, CoverageTexture)
        SHADER_PARAMETER_RDG_TEXTURE(Texture2D<float4>, PreHairSceneColor)
        RENDER_TARGET_BINDING_SLOTS()
    END_SHADER_PARAMETER_STRUCT()

    static bool ShouldCompilePermutation(const FGlobalShaderPermutationParameters& parameters)
    {
        return IsHairStrandsSupported(EHairStrandsShaderType::Strands, parameters.Platform);
    }
};
IMPLEMENT_GLOBAL_SHADER(FSpHairStrandsAsProxyIdsPS, "/Plugin/SpCore/SpHairStrandsAsProxyIds.usf", "MainPS", SF_Pixel);

bool ProxyRenderer::hasHairStrands_RenderThread(const FSceneView& view)
{
    // HairStrandsMeshElements is only available on FViewInfo, which is a renderer-private type, see
    // ProxyRenderer::renderHairStrandsAsSpProxyIds_RenderThread(...). HairStrandsMeshElements contains the hair strands
    // that are visible in view. The renderer can compute hair strands visibility even if HairStrandsMeshElements is
    // empty, e.g., for hair strands that are only visible in shadow views (see FHairStrandsMacroGroupData and
    // CreateHairStrandsMacroGroups(...) in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsMacroGroup.cpp),
    // but in this case, there are no hair strands pixels in view.
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);
    return !view_info.HairStrandsMeshElements.IsEmpty();
}

void ProxyRenderer::renderHairStrandsAsSpProxyIds_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FPostProcessingInputs& inputs,
    const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids,
    bool skip_unmapped_hair_groups,
    float coverage_threshold,
    FRDGTextureRef pre_hair_scene_color)
{
    // FHairStrandsViewData is only available on FViewInfo, which is a renderer-private type. The renderer always
    // passes an FViewInfo to FSceneViewExtensionBase::PrePostProcessPass_RenderThread(...) (see
    // FDeferredShadingSceneRenderer::Render(...) in Engine/Source/Runtime/Renderer/Private/DeferredShadingRenderer.cpp).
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

    // The engine assigns a sequential MaterialId to each hair group in our view (see InternalUpdateMacroGroup(...) in
    // Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsMacroGroup.cpp), and stores it in each hair sample,
    // so we build a table that maps each MaterialId to a proxy ID. When rendering proxy IDs, we only render the components
    // in our proxy mesh component manager's show-only lists (see the comment above ProxyMeshComponentManagerClass in
    // SpSceneCaptureComponent2D.h), so every hair group that produces visible samples should have a proxy ID. Hair groups
    // that we don't have proxy IDs for, e.g., hair groups that are only visible in shadow views, which don't have an
    // FPrimitiveSceneProxy, map to the reserved ID. We don't expect these hair groups to produce visible samples, so if
    // the reserved ID appears in our output, we treat it as an error downstream. If skip_unmapped_hair_groups is true,
    // these hair groups map to s_skipped_hair_group_id instead, and our pixel shader doesn't overwrite pixels where
    // they have the highest coverage.
    // Each hair sample only stores the lower 8 bits of its MaterialId (see PackHairVisControlPointMaterialId(...) in
    // Engine/Shaders/Private/HairStrands/HairStrandsVisibilityCommon.ush), so if our view contains more than 256 hair
    // groups, multiple hair groups share the same MaterialId in each hair sample. This is a limitation of the engine's
    // hair rendering, i.e., the engine applies the wrong materials in this case, so we assert that it doesn't happen.

    const uint32_t num_material_ids = 256;
    const uint32_t reserved_id = ProxyMeshComponentManager::getReservedId();
    uint32_t unmapped_id = reserved_id;
    if (skip_unmapped_hair_groups) {
        unmapped_id = s_skipped_hair_group_id;
    }
    std::vector<uint32_t> material_id_to_proxy_id(num_material_ids, reserved_id);
    int num_hair_groups = 0;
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
    // (see FRDGResource::Name in Engine/Source/Runtime/RenderCore/Public/RenderGraphResources.h), and
    // Unreal::toTCharPtr(...) returns a temporary object that would be destroyed at the end of this statement.
    FRDGBufferRef proxy_ids_buffer =
        CreateStructuredBuffer(
            graph_builder, TEXT("SpHairStrandsAsProxyIds"), sizeof(uint32_t), static_cast<uint32_t>(material_id_to_proxy_id.size()), material_id_to_proxy_id.data(), material_id_to_proxy_id.size()*sizeof(uint32_t));

    FSpHairStrandsAsProxyIdsPS::FParameters* parameters = graph_builder.AllocParameters<FSpHairStrandsAsProxyIdsPS::FParameters>();
    parameters->TileData.ViewMin            = view_info.ViewRect.Min;
    parameters->TileData.bRectPrimitive     = tile_data.bRectPrimitive;
    parameters->TileData.TileType           = static_cast<uint32>(tile_type);
    parameters->TileData.ViewInvSize        = FVector2f(1.0f/view_info.ViewRect.Width(), 1.0f/view_info.ViewRect.Height());
    parameters->TileData.TileDataBuffer     = tile_data.GetTileBufferSRV(tile_type);
    parameters->TileData.TileIndirectBuffer = tile_data.TileIndirectDrawBuffer;
    parameters->View                        = view_info.ViewUniformBuffer;
    parameters->NodeIndex                   = visibility_data.NodeIndex;
    parameters->NodeVisData                 = graph_builder.CreateSRV(visibility_data.NodeVisData);
    parameters->ProxyIds                    = graph_builder.CreateSRV(proxy_ids_buffer);
    parameters->RenderTargets[0]            = FRenderTargetBinding((*inputs.SceneTextures)->SceneColorTexture, ERenderTargetLoadAction::ELoad);

    // A hair pixel's coverage is the fraction of the pixel covered by hair, i.e., the opacity with which the renderer
    // composites hair over the scene, so pixels with low coverage are mostly whatever is behind the hair. Our pixel
    // shader compares the fraction of the pixel covered by the winning hair group against the threshold. We compile
    // the coverage test into a separate permutation, so the default case doesn't need any extra textures.
    SP_ASSERT(coverage_threshold >= 0.0f && coverage_threshold <= 1.0f);
    bool use_coverage_threshold = coverage_threshold > 0.0f;
    if (use_coverage_threshold) {
        SP_ASSERT(visibility_data.CoverageTexture);
        SP_ASSERT(pre_hair_scene_color);
        parameters->CoverageThreshold = coverage_threshold;
        parameters->CoverageTexture   = visibility_data.CoverageTexture;
        parameters->PreHairSceneColor = pre_hair_scene_color;
    }

    FSpHairStrandsAsProxyIdsPS::FPermutationDomain permutation_vector;
    permutation_vector.Set<FSpHairStrandsAsProxyIdsPS::FUseCoverageThreshold>(use_coverage_threshold);

    TShaderMapRef<FSpHairTilePassVS> vertex_shader(view_info.ShaderMap);
    TShaderMapRef<FSpHairStrandsAsProxyIdsPS> pixel_shader(view_info.ShaderMap, permutation_vector);
    const FIntRect view_rect = view_info.ViewRect;

    graph_builder.AddPass(
        RDG_EVENT_NAME("SpHairStrandsAsProxyIds"),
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

//
// SPEAR proxy ID rendering for hair cards and meshes
//

// Hair cards and hair meshes are both rendered with FHairCardsVertexFactory (see FHairGroupInstance::FCards and
// FHairGroupInstance::FMeshes in Engine/Plugins/Runtime/HairStrands/Source/HairStrandsCore/Public/GroomInstance.h), so
// we only need to compile our shaders for that vertex factory.
static bool shouldCompileHairCardsAndMeshesAsSpProxyIdsShader(const FMeshMaterialShaderPermutationParameters& parameters)
{
    return
        IsHairStrandsSupported(EHairStrandsShaderType::Cards, parameters.Platform) &&
        Unreal::toStdString(parameters.VertexFactoryType->GetFName()) == "FHairCardsVertexFactory";
}

// Adapted from FHitProxyVS in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp.
class FSpHairCardsAndMeshesAsProxyIdsVS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpHairCardsAndMeshesAsProxyIdsVS, MeshMaterial);
public:
    FSpHairCardsAndMeshesAsProxyIdsVS() = default;
    FSpHairCardsAndMeshesAsProxyIdsVS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer) {}

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileHairCardsAndMeshesAsSpProxyIdsShader(parameters);
    }
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpHairCardsAndMeshesAsProxyIdsVS, TEXT("/Plugin/SpCore/SpHairCardsAndMeshesAsProxyIds.usf"), TEXT("MainVS"), SF_Vertex);

// Adapted from FHitProxyShaderElementData in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp.
class FSpHairCardsAndMeshesAsProxyIdsShaderElementData : public FMeshMaterialShaderElementData
{
public:
    uint32_t proxy_id_ = 0;
    float opacity_threshold_ = 0.0f;
    float depth_bias_ = 0.0f;
    float slope_scaled_depth_bias_ = 0.0f;
};

// Adapted from FHitProxyPS in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp.
class FSpHairCardsAndMeshesAsProxyIdsPS : public FMeshMaterialShader
{
    DECLARE_SHADER_TYPE(FSpHairCardsAndMeshesAsProxyIdsPS, MeshMaterial);
public:
    FSpHairCardsAndMeshesAsProxyIdsPS() = default;
    FSpHairCardsAndMeshesAsProxyIdsPS(const ShaderMetaType::CompiledShaderInitializerType& initializer) : FMeshMaterialShader(initializer)
    {
        // SPF_Optional because the shader compiler can remove our parameters from materials that discard every pixel
        // (see FHitProxyPS::FHitProxyPS(...)), and it removes SpOpacityThreshold from materials that aren't translucent.
        SpProxyId.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpProxyId"), SPF_Optional);
        SpOpacityThreshold.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpOpacityThreshold"), SPF_Optional);
        SpDepthBias.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpDepthBias"), SPF_Optional);
        SpSlopeScaledDepthBias.Bind(initializer.ParameterMap, Unreal::toTCharPtr("SpSlopeScaledDepthBias"), SPF_Optional);
    }

    static bool ShouldCompilePermutation(const FMeshMaterialShaderPermutationParameters& parameters)
    {
        return shouldCompileHairCardsAndMeshesAsSpProxyIdsShader(parameters);
    }

    void GetShaderBindings(
        const FScene* scene,
        ERHIFeatureLevel::Type feature_level,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        const FSpHairCardsAndMeshesAsProxyIdsShaderElementData& shader_element_data,
        FMeshDrawSingleShaderBindings& shader_bindings) const
    {
        FMeshMaterialShader::GetShaderBindings(scene, feature_level, primitive_scene_proxy, material_render_proxy, material, shader_element_data, shader_bindings);
        shader_bindings.Add(SpProxyId, shader_element_data.proxy_id_);
        shader_bindings.Add(SpOpacityThreshold, shader_element_data.opacity_threshold_);
        shader_bindings.Add(SpDepthBias, shader_element_data.depth_bias_);
        shader_bindings.Add(SpSlopeScaledDepthBias, shader_element_data.slope_scaled_depth_bias_);
    }

    LAYOUT_FIELD(FShaderParameter, SpProxyId);
    LAYOUT_FIELD(FShaderParameter, SpOpacityThreshold);
    LAYOUT_FIELD(FShaderParameter, SpDepthBias);
    LAYOUT_FIELD(FShaderParameter, SpSlopeScaledDepthBias);
};
IMPLEMENT_MATERIAL_SHADER_TYPE(, FSpHairCardsAndMeshesAsProxyIdsPS, TEXT("/Plugin/SpCore/SpHairCardsAndMeshesAsProxyIds.usf"), TEXT("MainPS"), SF_Pixel);

// Adapted from FHitProxyMeshProcessor in Engine/Source/Runtime/Renderer/Private/SceneHitProxyRendering.cpp.
class FSpHairCardsAndMeshesAsProxyIdsMeshProcessor : public FMeshPassProcessor
{
public:
    FSpHairCardsAndMeshesAsProxyIdsMeshProcessor(
        const FScene* scene,
        const FSceneView* view,
        FMeshPassDrawListContext* draw_list_context,
        const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids,
        bool skip_unmapped_hair_groups,
        bool translucent,
        float opacity_threshold,
        float depth_bias,
        float slope_scaled_depth_bias)
        : FMeshPassProcessor(EMeshPass::Num, scene, view->GetFeatureLevel(), view, draw_list_context)
        , prim_id_to_proxy_ids_(prim_id_to_proxy_ids)
        , skip_unmapped_hair_groups_(skip_unmapped_hair_groups)
        , translucent_(translucent)
        , opacity_threshold_(opacity_threshold)
        , depth_bias_(depth_bias)
        , slope_scaled_depth_bias_(slope_scaled_depth_bias)
    {
        // Opaque and masked hair cards have already written their depth in the base pass, and we compute our vertex
        // positions exactly like the base pass does, plus small depth biases that absorb rounding errors (see
        // SpHairCardsAndMeshesAsProxyIds.usf), so each hair card passes the depth test exactly where it's visible, and
        // we don't need to write depth. Translucent hair cards don't write depth, so we write depth to resolve
        // overlapping translucent hair cards in depth order, see ProxyRenderer::renderHairCardsAndMeshesAsSpProxyIds_RenderThread(...).
        render_state_.SetBlendState(TStaticBlendState<>::GetRHI());
        if (translucent_) {
            render_state_.SetDepthStencilState(TStaticDepthStencilState<true, CF_DepthNearOrEqual>::GetRHI());
        } else {
            render_state_.SetDepthStencilState(TStaticDepthStencilState<false, CF_DepthNearOrEqual>::GetRHI());
        }
    }

    void AddMeshBatch(const FMeshBatch& RESTRICT mesh_batch, uint64 batch_element_mask, const FPrimitiveSceneProxy* RESTRICT primitive_scene_proxy, int32 static_mesh_id = -1) override
    {
        SP_ASSERT(primitive_scene_proxy);

        // Each hair cards mesh batch stores its hair group's FHairGroupPublicData as user data (see
        // FHairCardsSceneProxy::CreateMeshBatch(...) in Engine/Plugins/Runtime/HairStrands/Source/HairStrandsCore/Private/GroomComponent.cpp).
        // As in ProxyRenderer::renderHairStrandsAsSpProxyIds_RenderThread(...), hair groups that we don't have
        // proxy IDs for map to the reserved ID, which we treat as an error downstream, unless skip_unmapped_hair_groups_
        // is true, in which case we don't draw them.
        SP_ASSERT(mesh_batch.Elements.Num() == 1);
        const FHairGroupPublicData* hair_group_public_data = static_cast<const FHairGroupPublicData*>(mesh_batch.Elements[0].VertexFactoryUserData);
        SP_ASSERT(hair_group_public_data);
        uint32_t group_index = hair_group_public_data->GetGroupIndex();
        uint32_t prim_id = primitive_scene_proxy->GetPrimitiveComponentId().PrimIDValue;
        uint32_t reserved_id = ProxyMeshComponentManager::getReservedId();
        uint32_t proxy_id = reserved_id;
        if (Std::containsKey(prim_id_to_proxy_ids_, prim_id)) {
            const std::vector<uint32_t>& proxy_ids = prim_id_to_proxy_ids_.at(prim_id);
            SP_ASSERT(group_index < proxy_ids.size());
            proxy_id = proxy_ids.at(group_index);
            SP_ASSERT(proxy_id != reserved_id);
        } else if (skip_unmapped_hair_groups_) {
            return;
        }

        // Walk the material's fallback chain until we find a material whose shaders are available, see
        // FHitProxyMeshProcessor::AddMeshBatch(...). The chain ends with the default surface material, which is a special
        // engine material, so our shaders are always compiled for it (see shouldCompileHairCardsAndMeshesAsSpProxyIdsShader(...)).
        // So if we reach the end of the chain without adding the mesh batch, something has gone wrong.
        bool added = false;
        const FMaterialRenderProxy* material_render_proxy = mesh_batch.MaterialRenderProxy;
        while (material_render_proxy) {
            const FMaterial* material = material_render_proxy->GetMaterialNoFallback(FeatureLevel);
            if (material && material->GetRenderingThreadShaderMap()) {
                added = tryAddMeshBatch(mesh_batch, batch_element_mask, primitive_scene_proxy, static_mesh_id, *material_render_proxy, *material, proxy_id);
                if (added) {
                    break;
                }
            }
            material_render_proxy = material_render_proxy->GetFallback(FeatureLevel);
        }
        SP_ASSERT(added);
    }

private:
    bool tryAddMeshBatch(
        const FMeshBatch& mesh_batch,
        uint64 batch_element_mask,
        const FPrimitiveSceneProxy* primitive_scene_proxy,
        int32 static_mesh_id,
        const FMaterialRenderProxy& material_render_proxy,
        const FMaterial& material,
        uint32_t proxy_id)
    {
        // We only draw hair cards whose blend mode matches translucent_, see
        // ProxyRenderer::renderHairCardsAndMeshesAsSpProxyIds_RenderThread(...). In this case, there is nothing to add,
        // so we return true to stop walking the material's fallback chain.
        if (IsTranslucentBlendMode(material) != translucent_) {
            return true;
        }

        FMaterialShaderTypes shader_types;
        shader_types.AddShaderType<FSpHairCardsAndMeshesAsProxyIdsVS>();
        shader_types.AddShaderType<FSpHairCardsAndMeshesAsProxyIdsPS>();
        FMaterialShaders shaders;
        if (!material.TryGetShaders(shader_types, mesh_batch.VertexFactory->GetType(), shaders)) {
            return false;
        }

        TMeshProcessorShaders<FSpHairCardsAndMeshesAsProxyIdsVS, FSpHairCardsAndMeshesAsProxyIdsPS> pass_shaders;
        shaders.TryGetVertexShader(pass_shaders.VertexShader);
        shaders.TryGetPixelShader(pass_shaders.PixelShader);

        FSpHairCardsAndMeshesAsProxyIdsShaderElementData shader_element_data;
        shader_element_data.InitializeMeshMaterialData(ViewIfDynamicMeshCommand, primitive_scene_proxy, mesh_batch, static_mesh_id, false);
        shader_element_data.proxy_id_ = proxy_id;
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

    const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids_;
    bool skip_unmapped_hair_groups_ = false;
    bool translucent_ = false;
    float opacity_threshold_ = 0.0f;
    float depth_bias_ = 0.0f;
    float slope_scaled_depth_bias_ = 0.0f;
    FMeshPassProcessorRenderState render_state_;
};

BEGIN_SHADER_PARAMETER_STRUCT(FSpHairCardsAndMeshesAsProxyIdsPassParameters, )
    SHADER_PARAMETER_STRUCT_INCLUDE(FViewShaderParameters, View)
    SHADER_PARAMETER_STRUCT_INCLUDE(FInstanceCullingDrawParams, InstanceCullingDrawParams)
    RENDER_TARGET_BINDING_SLOTS()
END_SHADER_PARAMETER_STRUCT()

void ProxyRenderer::renderHairCardsAndMeshesAsSpProxyIds_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids,
    bool skip_unmapped_hair_groups,
    FRDGTextureRef scene_color,
    FRDGTextureRef scene_depth,
    bool translucent,
    float opacity_threshold,
    float depth_bias,
    float slope_scaled_depth_bias)
{
    SP_ASSERT(scene_color);
    SP_ASSERT(scene_depth);
    SP_ASSERT(opacity_threshold >= 0.0f && opacity_threshold <= 1.0f);
    SP_ASSERT(depth_bias >= 0.0f);
    SP_ASSERT(slope_scaled_depth_bias >= 0.0f);

    // HairCardsMeshElements is only available on FViewInfo, which is a renderer-private type, see
    // ProxyRenderer::renderHairStrandsAsSpProxyIds_RenderThread(...).
    SP_ASSERT(view.bIsViewInfo);
    const FViewInfo& view_info = static_cast<const FViewInfo&>(view);

    if (view_info.HairCardsMeshElements.IsEmpty()) {
        return;
    }

    // We only pay for a translucent pass, including its depth copy, if there are translucent hair cards to draw. We
    // check each mesh batch's material the same way FSpHairCardsAndMeshesAsProxyIdsMeshProcessor::AddMeshBatch(...)
    // does, i.e., if a material's shaders aren't available, it falls back to the default material, which is opaque.
    if (translucent) {
        bool has_translucent_hair_cards = false;
        for (auto& mesh_batch_and_relevance : view_info.HairCardsMeshElements) {
            SP_ASSERT(mesh_batch_and_relevance.Mesh);
            SP_ASSERT(mesh_batch_and_relevance.Mesh->MaterialRenderProxy);
            const FMaterial& material = mesh_batch_and_relevance.Mesh->MaterialRenderProxy->GetIncompleteMaterialWithFallback(view_info.GetFeatureLevel());
            if (IsTranslucentBlendMode(material)) {
                has_translucent_hair_cards = true;
                break;
            }
        }
        if (!has_translucent_hair_cards) {
            return;
        }

        // The renderer would draw translucent hair cards with their own lit materials, blending them into the proxy
        // IDs behind them, and we don't overwrite pixels whose opacity is at or below opacity_threshold, so the
        // Translucency show flag must be disabled in scene captures (see engine_show_flag_settings["sp_proxy_ids"] in
        // editor/create_asset_bp_camera_sensor.py). We allow it in the viewport, where blending is harmless, see
        // ASpProxyIdsVisualizerComponentManager.
        SP_ASSERT(view_info.Family);
        if (view_info.bIsSceneCapture) {
            SP_ASSERT(!view_info.Family->EngineShowFlags.Translucency);
        }
    }

    SP_ASSERT(view_info.Family);
    SP_ASSERT(view_info.Family->Scene);

    const FScene* scene = view_info.Family->Scene->GetRenderScene();
    SP_ASSERT(scene);

    // FViewInfo::GetShaderParameters() isn't exported from the Renderer module, so we fill in FViewShaderParameters
    // ourselves (see FViewInfo::GetShaderParameters() in Engine/Source/Runtime/Renderer/Private/SceneRendering.cpp).
    FSpHairCardsAndMeshesAsProxyIdsPassParameters* parameters = graph_builder.AllocParameters<FSpHairCardsAndMeshesAsProxyIdsPassParameters>();

    parameters->View.View          = view_info.ViewUniformBuffer;
    parameters->View.InstancedView = view_info.GetInstancedViewUniformBuffer();
    parameters->RenderTargets[0]   = FRenderTargetBinding(scene_color, ERenderTargetLoadAction::ELoad);

    // Translucent hair cards write depth, so overlapping translucent hair cards are resolved in depth order, and pixels
    // whose opacity is at or below opacity_threshold are discarded, so they don't write depth. We write to a copy of
    // scene_depth, because the renderer doesn't expect translucent geometry in scene depth. RDG resources store a raw
    // pointer to their name, so we use TEXT(...) instead of Unreal::toTCharPtr(...), see
    // ProxyRenderer::renderHairStrandsAsSpProxyIds_RenderThread(...).
    if (translucent) {
        SP_ASSERT(scene_depth->Desc.NumSamples == 1);
        FRDGTextureRef scene_depth_copy = graph_builder.CreateTexture(scene_depth->Desc, TEXT("SpHairCardsAndMeshesAsProxyIdsSceneDepth"));
        AddCopyTexturePass(graph_builder, scene_depth, scene_depth_copy);
        parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_depth_copy, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthWrite_StencilNop);
    } else {
        parameters->RenderTargets.DepthStencil = FDepthStencilBinding(scene_depth, ERenderTargetLoadAction::ELoad, ERenderTargetLoadAction::ELoad, FExclusiveDepthStencil::DepthRead_StencilNop);
    }

    // AddSimpleMeshPass(...) calls our lambda immediately, so it's safe to capture by reference.
    AddSimpleMeshPass(
        graph_builder, parameters, scene, view_info, nullptr, RDG_EVENT_NAME("SpHairCardsAndMeshesAsProxyIds"), view_info.ViewRect,
        [&view_info, scene, &prim_id_to_proxy_ids, skip_unmapped_hair_groups, translucent, opacity_threshold, depth_bias, slope_scaled_depth_bias](FDynamicPassMeshDrawListContext* draw_list_context) -> void {
            FSpHairCardsAndMeshesAsProxyIdsMeshProcessor mesh_processor(
                scene, &view_info, draw_list_context, prim_id_to_proxy_ids, skip_unmapped_hair_groups, translucent, opacity_threshold, depth_bias, slope_scaled_depth_bias);
            for (auto& mesh_batch_and_relevance : view_info.HairCardsMeshElements) {
                SP_ASSERT(mesh_batch_and_relevance.Mesh);
                mesh_processor.AddMeshBatch(*mesh_batch_and_relevance.Mesh, ~0ull, mesh_batch_and_relevance.PrimitiveSceneProxy);
            }
        });
}

//
// SPEAR proxy ID rendering for hair
//

FRDGTextureRef ProxyRenderer::renderPreHairSceneColor_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FRenderTargetBindingSlots& render_targets,
    const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids,
    bool skip_unmapped_hair_groups,
    float coverage_threshold,
    float opacity_threshold,
    float depth_bias,
    float slope_scaled_depth_bias)
{
    // The renderer composites hair into scene color after the base pass and before post-processing (see
    // FDeferredShadingSceneRenderer::Render(...) in Engine/Source/Runtime/Renderer/Private/DeferredShadingRenderer.cpp),
    // so we copy scene color here, and renderHairStrandsAsSpProxyIds_RenderThread(...) uses our copy for hair pixels
    // whose coverage is below the threshold. We only need our copy if the view contains hair strands.
    if (coverage_threshold == 0.0f || !hasHairStrands_RenderThread(view)) {
        return nullptr;
    }

    FRDGTextureRef scene_color = render_targets[0].GetTexture();
    SP_ASSERT(scene_color);
    SP_ASSERT(scene_color->Desc.NumSamples == 1);

    // RDG resources store a raw pointer to their name, so we use TEXT(...) instead of Unreal::toTCharPtr(...), see
    // renderHairStrandsAsSpProxyIds_RenderThread(...).
    FRDGTextureRef pre_hair_scene_color = graph_builder.CreateTexture(scene_color->Desc, TEXT("SpPreHairSceneColor"));
    AddCopyTexturePass(graph_builder, scene_color, pre_hair_scene_color);

    // Opaque and masked hair cards are lit like any other opaque geometry, so they aren't proxy IDs in our copy yet.
    // We draw them here, so low-coverage hair pixels in front of hair cards get the hair cards' proxy IDs.
    // Translucent hair cards are rendered after hair strands, so they don't belong in our copy.
    bool translucent = false;
    renderHairCardsAndMeshesAsSpProxyIds_RenderThread(
        graph_builder, view, prim_id_to_proxy_ids, skip_unmapped_hair_groups, pre_hair_scene_color, render_targets.DepthStencil.GetTexture(), translucent,
        opacity_threshold, depth_bias, slope_scaled_depth_bias);

    return pre_hair_scene_color;
}

void ProxyRenderer::renderHairAsSpProxyIds_RenderThread(
    FRDGBuilder& graph_builder,
    const FSceneView& view,
    const FPostProcessingInputs& inputs,
    const std::map<uint32_t, std::vector<uint32_t>>& prim_id_to_proxy_ids,
    bool skip_unmapped_hair_groups,
    float coverage_threshold,
    float opacity_threshold,
    float depth_bias,
    float slope_scaled_depth_bias,
    FRDGTextureRef pre_hair_scene_color)
{
    // We draw in the same order as the renderer: opaque and masked hair cards, then hair strands, which overwrite
    // opaque and masked hair cards behind them, then translucent hair cards, which overwrite hair strands behind them.
    FRDGTextureRef scene_color = (*inputs.SceneTextures)->SceneColorTexture;
    FRDGTextureRef scene_depth = (*inputs.SceneTextures)->SceneDepthTexture;

    bool translucent;

    translucent = false;
    renderHairCardsAndMeshesAsSpProxyIds_RenderThread(
        graph_builder, view, prim_id_to_proxy_ids, skip_unmapped_hair_groups, scene_color, scene_depth, translucent, opacity_threshold, depth_bias, slope_scaled_depth_bias);

    renderHairStrandsAsSpProxyIds_RenderThread(
        graph_builder, view, inputs, prim_id_to_proxy_ids, skip_unmapped_hair_groups, coverage_threshold, pre_hair_scene_color);

    translucent = true;
    renderHairCardsAndMeshesAsSpProxyIds_RenderThread(
        graph_builder, view, prim_id_to_proxy_ids, skip_unmapped_hair_groups, scene_color, scene_depth, translucent, opacity_threshold, depth_bias, slope_scaled_depth_bias);
}
