//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpSceneCaptureComponent2D.h"

#include <stdint.h> // uint32_t, uint64_t

#include <chrono>
#include <cstring> // std::memcpy
#include <map>
#include <memory>  // std::construct_at, std::destroy_at, std::make_unique
#include <numeric> // std::accumulate
#include <ranges>  // std::views::filter, std::views::transform
#include <set>
#include <string>
#include <utility> // std::move, std::pair
#include <vector>

#include <Application/ThrottleManager.h> // FSlateThrottleManager
#include <Camera/CameraTypes.h>          // ECameraProjectionMode
#include <Components/PrimitiveComponent.h>
#include <Components/SceneCaptureComponent.h>
#include <Components/SceneCaptureComponent2D.h>
#include <Containers/Array.h>
#include <CoreGlobals.h>                 // GIsEditor
#include <Delegates/IDelegateInstance.h> // FDelegateHandle
#include <Engine/Engine.h>               // GEngine
#include <Engine/EngineBaseTypes.h>      // ELevelTick
#include <Engine/World.h>                // FWorldDelegates, UWorld
#include <GameFramework/Actor.h>
#include <HAL/IConsoleManager.h>         // ECVF_SetByCode
#include <Interfaces/Interface_PostProcessVolume.h>
#include <Materials/MaterialInterface.h> // UMaterialInterface
#include <MaterialSceneTextureId.h>      // ESceneTextureId
#include <Math/Color.h>                  // FLinearColor
#include <Math/UnrealMathUtility.h>      // FMath
#include <Math/Vector2D.h>               // FVector2f
#include <RendererInterface.h>           // FPooledRenderTargetDesc, IPooledRenderTarget
#include <RenderGraphBuilder.h>          // FRDGBuilder
#include <RenderingThread.h>             // ENQUEUE_RENDER_COMMAND, FlushRenderingCommands
#include <RHICommandList.h>              // EImmediateFlushType, ERHIAccess, FRHICommandListImmediate, FRHITexture, FRHITransitionInfo
#include <SceneManagement.h>             // FSceneViewStateInterface
#include <SceneRenderBuilderInterface.h> // ISceneRenderBuilder
#include <SceneTexturesConfig.h>         // FSceneTextureUniformParameters
#include <SceneView.h>                   // FSceneView, FSceneViewFamily
#include <SceneViewExtension.h>          // FSceneViewExtensions
#include <ShaderParameterMacros.h>       // FRenderTargetBindingSlots
#include <Templates/RefCounting.h>       // TRefCountPtr
#include <Templates/SharedPointer.h>     // TSharedPtr
#include <Templates/UniquePtr.h>         // TUniquePtr
#include <TextureResource.h>             // FTextureRenderTargetResource
#include <UObject/UObjectGlobals.h>      // LoadObject, NewObject
#include <UObject/WeakInterfacePtr.h>    // TWeakInterfacePtr

// internal headers need custom include paths in SpModuleRules.Build.cs
#include <PostProcess/PostProcessInputs.h> // FPostProcessingInputs
#include <SceneTextures.h>                 // FSceneTextures, FTransientUserSceneTexture

// private headers need custom include paths in SpModuleRules.Build.cs
#include <SceneRendering.h> // FViewFamilyInfo

#include "SpCore/Assert.h"
#include "SpCore/Boost.h"
#include "SpCore/HitProxyIdRenderer.h"
#include "SpCore/Log.h"
#include "SpCore/ProxyMeshComponentManager.h"
#include "SpCore/SharedMemory.h"
#include "SpCore/SpArray.h"
#include "SpCore/SpFuncComponent.h"
#include "SpCore/SpLightingOnlyRenderer.h"
#include "SpCore/SpProxyIdRenderer.h"
#include "SpCore/SpProxyMeshComponentManager.h"
#include "SpCore/SpRendererUtils.h"
#include "SpCore/SpResolveToOpaqueRenderer.h"
#include "SpCore/SpSceneViewExtension.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

USpSceneCaptureComponent2D::USpSceneCaptureComponent2D()
{
    SpFuncComponent = UnrealUtils::createSceneComponentInsideOwnerConstructor<USpFuncComponent>(this, "sp_func_component");
    SP_ASSERT(SpFuncComponent);

    // we want to be able to capture the scene even when the game is paused; note that we don't set PrimaryActorTick.TickGroup
    // because we don't want to interfere with when the base class component gets ticked
    PrimaryComponentTick.bCanEverTick        = true;
    PrimaryComponentTick.bTickEvenWhenPaused = true;

    SetVisibility(false); // disable rendering to texture
}

void USpSceneCaptureComponent2D::BeginPlay()
{
    USceneCaptureComponent2D::BeginPlay();
    bIsInitialized = false;
}

void USpSceneCaptureComponent2D::EndPlay(const EEndPlayReason::Type end_play_reason)
{
    Terminate();
    USceneCaptureComponent2D::EndPlay(end_play_reason);
}

void USpSceneCaptureComponent2D::TickComponent(float delta_time, ELevelTick level_tick, FActorComponentTickFunction* this_tick_function)
{
    // When we're initialized, we skip USceneCaptureComponent2D::TickComponent(...), because it would add this
    // component to the engine's deferred capture queue, and we capture explicitly in worldTickEndHandler(...) instead
    // (see the comments there).
    if (IsInitialized()) {
        USceneCaptureComponent::TickComponent(delta_time, level_tick, this_tick_function);
    } else {
        USceneCaptureComponent2D::TickComponent(delta_time, level_tick, this_tick_function);
    }
}

void USpSceneCaptureComponent2D::UpdateSceneCaptureContents(FSceneInterface* scene, ISceneRenderBuilder& scene_render_builder)
{
    // Every capture path calls this function, i.e., USceneCaptureComponent2D::CaptureScene(), the engine's deferred
    // capture queue (see USceneCaptureComponent::UpdateDeferredCaptures(...) in Engine/Source/Runtime/Engine/Private/Components/SceneCaptureComponent.cpp),
    // and our worldTickEndHandler(...), so we dispatch to our hit proxy pass here (see HitProxyIdRenderer::renderHitProxies(...)
    // in HitProxyIdRenderer.cpp).

    if (IsInitialized() && constant_render_state_.need_sp_resolve_to_opaque_rendering_) {

        // getOutputBuffers(...) reads console variables, so we call it here on the game thread.
        FSpResolveToOpaqueRenderSettings sp_resolve_to_opaque_render_settings = ResolveToOpaqueRenderSettings;
        std::set<SpResolveToOpaqueBufferId> sp_resolve_to_opaque_output_buffers = SpResolveToOpaqueRenderer::getOutputBuffers(
            constant_render_state_.sp_resolve_to_opaque_scene_textures_, sp_resolve_to_opaque_render_settings);

        ENQUEUE_RENDER_COMMAND(SpUpdateResolveToOpaqueRenderState)([this, sp_resolve_to_opaque_render_settings, sp_resolve_to_opaque_output_buffers]
            (FRHICommandListImmediate& rhi_command_list_immediate) -> void {
                SP_ASSERT(dynamic_render_state_rt_.initialized_);
                SpResolveToOpaqueRenderer::updateSpResolveToOpaqueRenderState_RenderThread(
                    rhi_command_list_immediate, dynamic_render_state_rt_.sp_resolve_to_opaque_render_state_, sp_resolve_to_opaque_render_settings, sp_resolve_to_opaque_output_buffers);
            });
    }

    if (IsInitialized() && constant_render_state_.need_sp_lighting_only_rendering_) {

        FSpLightingOnlyRenderSettings sp_lighting_only_render_settings = LightingOnlyRenderSettings;

        ENQUEUE_RENDER_COMMAND(SpUpdateLightingOnlyRenderState)([this, sp_lighting_only_render_settings]
            (FRHICommandListImmediate& rhi_command_list_immediate) -> void {
                SP_ASSERT(dynamic_render_state_rt_.initialized_);
                SpLightingOnlyRenderer::updateSpLightingOnlyRenderState_RenderThread(rhi_command_list_immediate, dynamic_render_state_rt_.sp_lighting_only_render_state_, sp_lighting_only_render_settings);
            });
    }

    // Our proxy mesh component manager adds and removes the components that we need to render as it ticks, e.g., when a
    // groom component is spawned or becomes allowed, so we rebuild our show-only lists from the manager's current lists
    // before every capture. The render thread can't access these components, so we also key each component's proxy IDs
    // by its FPrimitiveComponentId, which SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...)
    // can look up via each primitive's FPrimitiveSceneProxy. Our render command executes before the render command that
    // USceneCaptureComponent2D::UpdateSceneCaptureContents(...) enqueues below.

    if (IsInitialized() && constant_render_state_.need_sp_proxy_id_rendering_) {
        ASpProxyMeshComponentManager* proxy_mesh_component_manager = Unreal::toPtr(proxy_mesh_component_manager_);
        SP_ASSERT(proxy_mesh_component_manager);
        ShowOnlyActors.Empty();
        ShowOnlyComponents.Empty();

        // Our proxy mesh component manager owns all proxy components.
        ShowOnlyActors.Add(proxy_mesh_component_manager);

        // In PIE, our proxy mesh component manager might not be initialized until its first tick, in which case there
        // are no show-only components to render.
        ShowOnlyComponentsDesc show_only_components_desc = SpProxyIdRenderer::getShowOnlyComponentsDesc({});

        // If our proxy mesh component manager is initialized, then use its show-only components.
        if (proxy_mesh_component_manager->IsInitialized()) {
            const std::map<uint32_t, ProxyMeshComponentData>& show_only_components = proxy_mesh_component_manager->getShowOnlyComponents();

            // It is possible for a non-proxy component to be destroyed after our proxy mesh component manager has
            // ticked, but before this function is called.
            for (auto& [non_proxy_component_id, proxy_mesh_component_data] : show_only_components) {
                if (Unreal::isValid(proxy_mesh_component_data.non_proxy_component_)) {
                    ShowOnlyComponents.Add(Unreal::toPtr(proxy_mesh_component_data.non_proxy_component_));
                }
            }

            show_only_components_desc = SpProxyIdRenderer::getShowOnlyComponentsDesc(show_only_components);
        }

        FSpProxyIdRenderSettings sp_proxy_id_render_settings = ProxyIdRenderSettings;

        ENQUEUE_RENDER_COMMAND(SpUpdateProxyIdRenderState)(
            [this, show_only_components_desc = std::move(show_only_components_desc), sp_proxy_id_render_settings] (FRHICommandListImmediate& rhi_command_list_immediate) mutable -> void {
                SP_ASSERT(dynamic_render_state_rt_.initialized_);
                SpProxyIdRenderer::updateSpProxyIdRenderState_RenderThread(rhi_command_list_immediate, dynamic_render_state_rt_.sp_proxy_id_render_state_, std::move(show_only_components_desc), sp_proxy_id_render_settings);
            });
    }

    // Now that we have prepared our dynamic render state, we can proceed with the capture.  

    if (IsInitialized() && constant_render_state_.need_hit_proxy_id_rendering_) {
        #if WITH_EDITOR // defined in an auto-generated header
            HitProxyIdRenderer::renderHitProxies(this, scene);
        #else
            SP_ASSERT(false);
        #endif
    } else {

        // See the comment above bUseScenePostProcessVolumes in SpSceneCaptureComponent2D.h. The engine blends the
        // world's post-process volumes into our view by iterating over UWorld::GetPostProcessVolumeIterator() (see UWorld::AddPostProcessingSettings(...)
        // in Engine/Source/Runtime/Engine/Private/World.cpp). This happens synchronously on the game thread inside USceneCaptureComponent2D::UpdateSceneCaptureContents(...)
        // (see SetupViewFamilyForSceneCapture(...) in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp),
        // so we temporarily remove the world's post-process volumes and then add them back. The engine re-sorts a volume
        // in the same way when its priority changes (see APostProcessVolume::PostEditChangeProperty(...) in Engine/Source/Runtime/Engine/Private/PostProcessVolume.cpp).
        // UWorld::AddPostProcessVolume(...) sorts the volumes by priority, so volumes with equal priority and size might
        // be added back in a different order, but this is harmless because the engine doesn't guarantee an order for
        // such volumes.

        UWorld* world = GetWorld();
        SP_ASSERT(world);
        std::vector<TWeakInterfacePtr<IInterface_PostProcessVolume>> post_process_volumes;

        if (!bUseScenePostProcessVolumes) {
            for (IInterface_PostProcessVolume& post_process_volume : world->GetPostProcessVolumeIterator()) {
                TWeakInterfacePtr<IInterface_PostProcessVolume> post_process_volume_ptr(&post_process_volume);
                SP_ASSERT(post_process_volume_ptr.IsValid()); // the engine requires every volume to be UObject-based
                post_process_volumes.push_back(post_process_volume_ptr);
            }
            for (auto& post_process_volume_ptr : post_process_volumes) {
                bool removed = world->RemovePostProcessVolume(post_process_volume_ptr.Get());
                SP_ASSERT(removed);
            }
        }

        USceneCaptureComponent2D::UpdateSceneCaptureContents(scene, scene_render_builder);

        if (!bUseScenePostProcessVolumes) {
            for (auto& post_process_volume_ptr : post_process_volumes) {
                world->AddPostProcessVolume(post_process_volume_ptr);
            }
        }
    }
}

void USpSceneCaptureComponent2D::Initialize()
{
    if (IsInitialized()) {
        return;
    }

    //
    // Fill in constant_render_state_, see ConstantRenderState in SpSceneCaptureComponent2D.h. This includes a snapshot
    // of the UPROPERTYs that we need after Initialize() returns, state that we derive from them, and the console
    // variables that we set while this component is initialized. We use this snapshot instead of the corresponding UPROPERTYs
    // for the rest of this function, so our resources are guaranteed to be consistent with it.
    //

    constant_render_state_.width_                               = Width;
    constant_render_state_.height_                              = Height;
    constant_render_state_.buffering_mode_                      = BufferingMode;
    constant_render_state_.read_primary_pixel_data_             = bReadPrimaryPixelData;
    constant_render_state_.use_shared_memory_                   = bUseSharedMemory;
    constant_render_state_.read_pixel_data_                     = bReadPixelData;
    constant_render_state_.capture_every_frame_                 = bCaptureEveryFrame;
    constant_render_state_.print_frame_time_every_frame_        = bPrintFrameTimeEveryFrame;
    constant_render_state_.read_pixels_every_frame_             = bReadPixelsEveryFrame;
    constant_render_state_.need_scene_view_extension_           = needSceneViewExtension();
    constant_render_state_.need_hit_proxy_id_rendering_         = needHitProxyIdRendering();
    constant_render_state_.need_sp_resolve_to_opaque_rendering_ = needSpResolveToOpaqueRendering();
    constant_render_state_.need_sp_lighting_only_rendering_     = needSpLightingOnlyRendering();
    constant_render_state_.need_sp_proxy_id_rendering_          = needSpProxyIdRendering();

    for (auto& name : UserSceneTextureNames) {
        SP_ASSERT(UserSceneTextureMaterialDescs.Contains(name));
        const FSpUserSceneTextureMaterialDesc& user_scene_texture_material_desc = UserSceneTextureMaterialDescs[name];
        SP_ASSERT(user_scene_texture_material_desc.Material);
        SP_ASSERT(user_scene_texture_material_desc.ResolutionDivisorWidth >= 1 && user_scene_texture_material_desc.ResolutionDivisorHeight >= 1);

        UserSceneTextureDesc user_scene_texture_desc;
        user_scene_texture_desc.internal_name_             = Unreal::createFName(user_scene_texture_material_desc.InternalName);
        user_scene_texture_desc.resolution_divisor_width_  = user_scene_texture_material_desc.ResolutionDivisorWidth;
        user_scene_texture_desc.resolution_divisor_height_ = user_scene_texture_material_desc.ResolutionDivisorHeight;
        Std::insert(constant_render_state_.user_scene_texture_descs_, Unreal::toStdString(name), std::move(user_scene_texture_desc));
    }

    // We resolve the scene textures that our post-process materials read, see the comments above Material and
    // bUseSpResolveToOpaqueRendering in SpSceneCaptureComponent2D.h.
    if (constant_render_state_.need_sp_resolve_to_opaque_rendering_) {
        for (auto scene_texture : MaterialSceneTextures) {
            constant_render_state_.sp_resolve_to_opaque_scene_textures_.insert(scene_texture.GetValue());
        }
        std::vector<std::string> names = Std::keys(constant_render_state_.user_scene_texture_descs_);
        if (SceneTexture != ESpSceneTexture::None) {
            names.push_back(Unreal::getStringFromEnumValue(SceneTexture));
        }
        for (auto& name : names) {
            std::set<ESceneTextureId> scene_textures = SpRendererUtils::getSceneTextures(name);
            constant_render_state_.sp_resolve_to_opaque_scene_textures_.insert(scene_textures.begin(), scene_textures.end());
        }
    }

    // By default (r.HairStrands.WriteGBufferData=1), hair strands only write a dummy normal and shading model into the GBuffer,
    // so our post-process materials would read a constant WorldNormal and no other GBuffer data for hair pixels. The
    // editor's buffer visualization modes write the entire GBuffer instead (see RenderHairComposition(...) in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsComposition.cpp).
    // So we set r.HairStrands.WriteGBufferData=3 to write the entire GBuffer while any component is initialized, and
    // restore the previous value when the last component is terminated. The renderer reads this variable directly on
    // the render thread, but it doesn't have the ECVF_RenderThreadSafe flag, so setting it on the game thread takes
    // effect immediately.

    // Custom stencil values are only rendered if r.CustomDepth=3 (see GetCustomDepthMode() in Engine/Source/Runtime/Engine/Private/SceneUtils.cpp),
    // so we set r.CustomDepth=3 while any component is initialized, and restore the previous value when the last
    // component is terminated. Setting r.CustomDepth flushes rendering commands and reregisters every component (see OnCustomDepthChanged(...)
    // in Engine/Source/Runtime/Engine/Private/SceneUtils.cpp), but ScopedConsoleVariable skips setting the value if it
    // wouldn't change. Our DefaultEngine.ini already sets r.CustomDepth=3, but other projects might not.

    bool verbose = true;
    std::string tag = "";
    bool set_with_current_priority = true;
    ScopedConsoleVariable scoped_console_variable;

    scoped_console_variable = ScopedConsoleVariable("r.HairStrands.WriteGBufferData", 3, verbose, ECVF_SetByCode, tag, set_with_current_priority);
    constant_render_state_.scoped_console_variables_.push_back(std::move(scoped_console_variable));

    scoped_console_variable = ScopedConsoleVariable("r.CustomDepth", 3, verbose, ECVF_SetByCode, tag, set_with_current_priority);
    constant_render_state_.scoped_console_variables_.push_back(std::move(scoped_console_variable));

    //
    // Now that constant_render_state_ is filled in, perform as much early state validation as possible.
    //

    // See the comment above Material in SpSceneCaptureComponent2D.h. We use this local variable instead of Material
    // for the rest of this function, so we never modify Material.
    UMaterialInterface* material = Material;
    if (!Material) {
        SP_ASSERT(MaterialSceneTextures.IsEmpty());
    }
    if (SceneTexture != ESpSceneTexture::None) {
        SP_ASSERT(!Material);
        std::string path = SpRendererUtils::getMaterialPath(Unreal::getStringFromEnumValue(SceneTexture));
        material = LoadObject<UMaterialInterface>(nullptr, Unreal::toFString(path));
        SP_ASSERT(material);
    }

    // Orthographic tiling renders one tile per frame, and advancing to the next tile is implemented in USceneCaptureComponent2D::TickComponent(...),
    // which we skip (see TickComponent(...) above).
    if (ProjectionType == ECameraProjectionMode::Orthographic) {
        SP_ASSERT(!GetEnableOrthographicTiling());
    }

    // Our camera sensor blueprints read some GBuffer values (e.g., Metallic, Roughness) using UInt8, which is only
    // lossless if the GBuffer stores these values as 8-bit unorm values. This is the case for the default r.GBufferFormat=1,
    // but not for r.GBufferFormat=5, which stores these values as 16-bit floats (see FetchLegacyGBufferInfo(...) in Engine/Source/Runtime/RenderCore/Private/GBufferInfo.cpp).
    if (material && ChannelDataType == ESpArrayDataType::UInt8) {
        int gbuffer_format = Unreal::getConsoleVariableValueAsInt("r.GBufferFormat");
        if (gbuffer_format != 1) {
            SP_LOG("WARNING: r.GBufferFormat is ", gbuffer_format, " (expected 1), so reading GBuffer values using UInt8 may lose precision.");
        }
    }

    // When the HitProxies show flag is enabled, we render a hit proxy pass ourselves after calling USceneCaptureComponent2D::UpdateSceneCaptureContents(...)
    // (see HitProxyIdRenderer::renderHitProxies(...) in HitProxyIdRenderer.cpp). This pass overwrites the render
    // target, doesn't execute any scene view extension callbacks, and it always renders the raw hit proxy IDs as 8-bit
    // BGRA values, so we validate the relevant component state here. We validate the render target state after creating
    // the render target below.
    if (constant_render_state_.need_hit_proxy_id_rendering_) {
        SP_ASSERT(GIsEditor); // hit proxies are only allocated in the editor, see FScene::RequiresHitProxies() in Engine/Source/Runtime/Renderer/Private/RendererScene.cpp
        SP_ASSERT(constant_render_state_.buffering_mode_ != ESpBufferingMode::DoubleBuffered);
        SP_ASSERT(constant_render_state_.user_scene_texture_descs_.empty());
        SP_ASSERT(!material);
        SP_ASSERT(!constant_render_state_.need_sp_resolve_to_opaque_rendering_);
        SP_ASSERT(!constant_render_state_.need_sp_proxy_id_rendering_);

        // Translucent primitives are included in the hit proxy pass if the user has enabled the global "Allow Select
        // Translucent" editor setting (UEditorPerProjectUserSettings::bAllowSelectTranslucent), or if the projection is
        // orthographic (see the FSceneRenderer constructor in Engine/Source/Runtime/Renderer/Private/SceneRendering.cpp).
        // So there is no way to exclude translucent primitives from an orthographic hit proxy pass, and we require the
        // user to enable this setting for orthographic projections, so the setting always describes the rendered output.

        bool is_perspective_projection = ProjectionType == ECameraProjectionMode::Perspective;
        if (bUseCustomProjectionMatrix) {
            is_perspective_projection = CustomProjectionMatrix.M[3][3] < 1.0f; // see FViewMatrices::IsPerspectiveProjection() in Engine/Source/Runtime/Engine/Public/SceneView.h
        }

        if (!is_perspective_projection) {
            SP_ASSERT(GEngine->AllowSelectTranslucent());
        }
    }

    // SpResolveToOpaqueRenderer modifies scene depth and the GBuffer after the base pass, so it would interfere with
    // SpLightingOnlyRenderer and with rendering proxy IDs.
    SP_ASSERT(!(constant_render_state_.need_sp_resolve_to_opaque_rendering_ && constant_render_state_.need_sp_lighting_only_rendering_));
    SP_ASSERT(!(constant_render_state_.need_sp_resolve_to_opaque_rendering_ && constant_render_state_.need_sp_proxy_id_rendering_));

    // When the LightingOnlyOverride show flag is enabled, we modify scene color, scene depth, and the GBuffer after
    // the base pass (see SpLightingOnlyRenderer), which would also interfere with rendering proxy IDs.
    SP_ASSERT(!(constant_render_state_.need_sp_lighting_only_rendering_ && constant_render_state_.need_sp_proxy_id_rendering_));

    //
    // TextureTarget
    //

    SavedState.TextureTarget = TextureTarget; // save the user's state that we modify below, so Terminate() can restore it exactly

    TextureTarget = NewObject<UTextureRenderTarget2D>(this);
    SP_ASSERT(TextureTarget);

    // The clear color is copied into the render target resource when it is created in InitAutoFormat(...), so we need
    // to set it before calling InitAutoFormat(...).
    if (constant_render_state_.need_sp_proxy_id_rendering_) {
        TextureTarget->ClearColor = ASpProxyMeshComponentManager::GetReservedIdAsLinearColor(); // never allocated as a proxy ID, so it can't be confused with rendered geometry
    } else {
        TextureTarget->ClearColor = FLinearColor(1.0f, 0.0f, 1.0f, 1.0f);                       // bright pink, so it is easy to distinguish from rendered pixels
    }

    if (bOverrideTextureRenderTargetFormat) {
        TextureTarget->RenderTargetFormat = TextureRenderTargetFormat;
    }

    // The sRGB flag is copied into the render target resource when it is created in InitAutoFormat(...) (see FTextureRenderTarget2DResource::GetCreateFlags()
    // in Engine/Source/Runtime/Engine/Private/TextureRenderTarget2D.cpp), so we need to fully configure the render
    // target before calling InitAutoFormat(...).
    if (bOverrideTextureRenderTargetSRGB) {
        TextureTarget->SRGB = bTextureRenderTargetSRGB;
    }

    if (bOverrideTextureRenderTargetForceLinearGamma) {
        TextureTarget->bForceLinearGamma = bTextureRenderTargetForceLinearGamma;
    }

    if (bOverrideTextureRenderTargetGamma) {
        TextureTarget->TargetGamma = TextureRenderTargetGamma;
    }

    TextureTarget->InitAutoFormat(constant_render_state_.width_, constant_render_state_.height_);

    if (constant_render_state_.need_hit_proxy_id_rendering_) {
        SP_ASSERT(TextureTarget->GetFormat() == PF_B8G8R8A8);
        SP_ASSERT(!TextureTarget->IsSRGB()); // otherwise the hit proxy IDs would be sRGB-encoded when they are copied into the render target,
                                             // see FTextureRenderTarget2DResource::GetCreateFlags() in Engine/Source/Runtime/Engine/Private/TextureRenderTarget2D.cpp
    }

    bool clear_render_target = true;
    TextureTarget->UpdateResourceImmediate(clear_render_target);

    //
    // PostProcessSettings
    //

    SavedState.WeightedBlendables = PostProcessSettings.WeightedBlendables; // save the user's state that we modify below, so Terminate() can restore it exactly

    if (material) {
        PostProcessSettings.AddBlendable(material, 1.0f); // updates WeightedBlendables
    }

    //
    // PrimitiveRenderMode, HiddenActors, ShowOnlyActors, ShowOnlyComponents
    //

    SavedState.PrimitiveRenderMode = PrimitiveRenderMode; // save the user's state that we modify below, so Terminate() can restore it exactly
    SavedState.HiddenActors        = HiddenActors;        // save the user's state that we modify below, so Terminate() can restore it exactly

    if (constant_render_state_.need_sp_proxy_id_rendering_) {
        // When rendering proxy IDs, PrimitiveRenderMode, ShowOnlyActors, and ShowOnlyComponents are reserved for our
        // proxy mesh component manager, see the comment above ProxyMeshComponentManagerClass in SpSceneCaptureComponent2D.h.
        // We rebuild ShowOnlyActors and ShowOnlyComponents before every capture in UpdateSceneCaptureContents(...).
        SP_ASSERT(PrimitiveRenderMode != ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList);
        SP_ASSERT(ShowOnlyActors.IsEmpty());
        SP_ASSERT(ShowOnlyComponents.IsEmpty());
        PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList;
        proxy_mesh_component_manager_ = UnrealUtils::findActorByClass<ASpProxyMeshComponentManager>(ProxyMeshComponentManagerClass, GetWorld());
        SP_ASSERT(Unreal::isValid(proxy_mesh_component_manager_));
    } else {
        std::vector<ASpProxyMeshComponentManager*> managers = UnrealUtils::findActorsByType<ASpProxyMeshComponentManager>(GetWorld()); // a scene might have a non-visualizer and a visualizer manager, so hide both
        for (auto manager : managers) {
            HiddenActors.Add(manager);
        }
    }

    //
    // Allocate CPU memory
    //

    {
        SpArrayDataType channel_data_type = Unreal::getEnumValueAs<SpArrayDataType, ESpArrayDataType>(ChannelDataType);
        uint64_t num_bytes                = constant_render_state_.height_*constant_render_state_.width_*NumChannelsPerPixel*SpArrayDataTypeUtils::getSizeOf(channel_data_type);

        texture_readback_desc_.width_                  = constant_render_state_.width_;
        texture_readback_desc_.height_                 = constant_render_state_.height_;
        texture_readback_desc_.num_channels_per_pixel_ = NumChannelsPerPixel;
        texture_readback_desc_.channel_data_type_      = channel_data_type;

        if (constant_render_state_.use_shared_memory_) {
            SP_ASSERT(!texture_readback_desc_.shared_memory_region_);
            texture_readback_desc_.shared_memory_region_ = std::make_unique<SharedMemoryRegion>(num_bytes);
            SP_ASSERT(texture_readback_desc_.shared_memory_region_);
            std::string shared_memory_name = "smem:sp_scene_capture_component_2d";
            texture_readback_desc_.shared_memory_view_ = SpArraySharedMemoryView(texture_readback_desc_.shared_memory_region_->getView(), shared_memory_name, SpArraySharedMemoryUsageFlags::ReturnValue);
            SpFuncComponent->registerSharedMemoryView(texture_readback_desc_.shared_memory_view_); // name needs to be unique per USpFuncComponent
        } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered || constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered) {
            texture_readback_desc_.scratchpad_.resize(num_bytes);
        }
    }

    //
    // Allocate readback buffers
    //

    if (constant_render_state_.buffering_mode_ == ESpBufferingMode::SingleBuffered || constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered) {
        texture_readback_desc_.rhi_gpu_texture_readbacks_ = {
            std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_A")), nullptr};
        SP_ASSERT(texture_readback_desc_.rhi_gpu_texture_readbacks_.at(0));
    } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered) {
        texture_readback_desc_.rhi_gpu_texture_readbacks_ = {
            std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_A")),
            std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_B")) };
        SP_ASSERT(texture_readback_desc_.rhi_gpu_texture_readbacks_.at(0));
        SP_ASSERT(texture_readback_desc_.rhi_gpu_texture_readbacks_.at(1));
    }

    //
    // Allocate scene view extension
    //

    SavedState.bAlwaysPersistRenderingState = bAlwaysPersistRenderingState; // save the user's state that we modify below, so Terminate() can restore it exactly

    if (constant_render_state_.need_scene_view_extension_) {
        // Our render command executes before any of our scene view extension's render-thread callbacks.
        ENQUEUE_RENDER_COMMAND(SpInitializeDynamicRenderState)(
            [this](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
                SP_ASSERT(!dynamic_render_state_rt_.initialized_);
                dynamic_render_state_rt_ = DynamicRenderState_RenderThread();
                dynamic_render_state_rt_.initialized_ = true;
            });

        // ensure that the underlying view-state data is stable across frames so CaptureViewFilter can match view-state
        // data to this component
        bAlwaysPersistRenderingState = true;
        scene_view_extension_ = FSceneViewExtensions::NewExtension<TSpSceneViewExtension<CaptureViewFilter, USpSceneCaptureComponent2D>>();
        scene_view_extension_->initialize(this, this); // handler, scene capture component
    }

    //
    // Allocate user scene textures
    //

    for (auto& [name, user_scene_texture_desc] : constant_render_state_.user_scene_texture_descs_) {

        // construct the desc in place because TextureReadbackDesc is non-movable (it holds a std::atomic)
        auto [itr, inserted] = user_scene_texture_readback_descs_.try_emplace(name);
        SP_ASSERT(inserted);
        TextureReadbackDesc& texture_readback_desc = itr->second;

        // we validated the material in our snapshot above
        PostProcessSettings.AddBlendable(UserSceneTextureMaterialDescs[Unreal::toFString(name)].Material, 1.0f);

        // Allocate memory. The engine allocates each UserSceneTexture using the scene color format (see FMinimalSceneTextures::FindOrAddUserSceneTexture(...)
        // in Engine/Source/Runtime/Renderer/Private/SceneTextures.cpp), so it is not possible to choose a format per UserSceneTexture.
        // Moreover, the scene color format is always PF_FloatRGBA when a UserSceneTexture is written during a scene
        // capture, regardless of r.SceneColorFormat. This is because post-processing is disabled for all scene capture
        // sources except SCS_FinalColorLDR, SCS_FinalColorHDR, and SCS_FinalToneCurveHDR (see CaptureNeedsSceneColor(...)
        // in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp), and these sources require an alpha
        // channel (see SceneCaptureRequiresAlphaChannel(...) in Engine/Source/Runtime/Renderer/Private/SceneRendering.cpp),
        // which forces PF_FloatRGBA (see GetSceneColorFormat(...) in Engine/Source/Runtime/Engine/Private/SceneTexturesConfig.cpp).
        // So we can always use 4-channel Float16 here, and we assert that the format is PF_FloatRGBA in postRenderViewFamily_RenderThread(...).

        int height                        = FMath::DivideAndRoundUp(constant_render_state_.height_, user_scene_texture_desc.resolution_divisor_height_);
        int width                         = FMath::DivideAndRoundUp(constant_render_state_.width_, user_scene_texture_desc.resolution_divisor_width_);
        int num_channels_per_pixel        = 4;
        SpArrayDataType channel_data_type = SpArrayDataType::Float16;
        uint64_t num_bytes                = height*width*num_channels_per_pixel*SpArrayDataTypeUtils::getSizeOf(channel_data_type);

        texture_readback_desc.width_                  = width;
        texture_readback_desc.height_                 = height;
        texture_readback_desc.num_channels_per_pixel_ = num_channels_per_pixel;
        texture_readback_desc.channel_data_type_      = channel_data_type;

        if (constant_render_state_.use_shared_memory_) {
            texture_readback_desc.shared_memory_region_ = std::make_unique<SharedMemoryRegion>(num_bytes);
            SP_ASSERT(texture_readback_desc.shared_memory_region_);
            std::string shared_memory_name = "smem:sp_scene_capture_component_2d:" + name;
            texture_readback_desc.shared_memory_view_ = SpArraySharedMemoryView(texture_readback_desc.shared_memory_region_->getView(), shared_memory_name, SpArraySharedMemoryUsageFlags::ReturnValue);
            SpFuncComponent->registerSharedMemoryView(texture_readback_desc.shared_memory_view_); // name needs to be unique per USpFuncComponent
        } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered || constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered) {
            texture_readback_desc.scratchpad_.resize(num_bytes);
        }

        // allocate readback buffers

        if (constant_render_state_.buffering_mode_ == ESpBufferingMode::SingleBuffered || constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered) {
            texture_readback_desc.rhi_gpu_texture_readbacks_ = {
                std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_A_" + name)), nullptr};
            SP_ASSERT(texture_readback_desc.rhi_gpu_texture_readbacks_.at(0));
        } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered) {
            texture_readback_desc.rhi_gpu_texture_readbacks_ = {
                std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_A_" + name)),
                std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_B_" + name)) };
            SP_ASSERT(texture_readback_desc.rhi_gpu_texture_readbacks_.at(0));
            SP_ASSERT(texture_readback_desc.rhi_gpu_texture_readbacks_.at(1));
        }
    }

    //
    // Initialize path tracer state
    //

    dynamic_path_tracer_state_ = DynamicPathTracerState();

    //
    // Initialize state for capturing explicitly at the end of each world tick
    //

    if (constant_render_state_.capture_every_frame_) {
        world_tick_end_handle_ = FWorldDelegates::OnWorldTickEnd.AddUObject(this, &USpSceneCaptureComponent2D::worldTickEndHandler);

        // Slate throttles expensive tasks while the user interacts with editor widgets (e.g., while a mouse button is
        // held down on a widget or a menu is open), and the throttle can remain engaged if the corresponding mouse up
        // event is never received (see FSlateApplication::ProcessMouseButtonDownEvent(...) and FSlateApplication::ProcessMouseButtonUpEvent(...)
        // in Engine/Source/Runtime/Slate/Private/Framework/Application/SlateApplication.cpp). While the throttle is
        // engaged, UEditorEngine::Tick(...) doesn't tick the editor world or any PIE worlds, so our worldTickEndHandler(...)
        // wouldn't execute (see Engine/Source/Editor/UnrealEd/Private/EditorEngine.cpp). So we disable the throttle
        // while this component is initialized. FSlateThrottleManager::DisableThrottle(...) is reference-counted, so
        // multiple components can be initialized and terminated in any order.
        FSlateThrottleManager::Get().DisableThrottle(true);
    }

    //
    // Initialize state for measuring "standalone" and "standalone + extra work" frame rates
    //

    if (constant_render_state_.print_frame_time_every_frame_ || constant_render_state_.read_pixels_every_frame_) {
        begin_frame_handle_ = FCoreDelegates::OnBeginFrame.AddUObject(this, &USpSceneCaptureComponent2D::beginFrameHandler);
    }

    if (constant_render_state_.read_pixels_every_frame_) {
        end_frame_handle_ = FCoreDelegates::OnEndFrame.AddUObject(this, &USpSceneCaptureComponent2D::endFrameHandler);
    }

    if (constant_render_state_.print_frame_time_every_frame_) {
        int num_samples = 100;
        previous_time_deltas_.set_capacity(num_samples);
    }

    //
    // Register SpFuncs
    //

    SpFuncComponent->registerFunc("enqueue_read_pixels", [this](SpFuncDataBundle& args) -> SpFuncDataBundle {
        SP_ASSERT(!constant_render_state_.read_pixels_every_frame_);

        if (constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs();
            enqueueReadPixelsDoubleBuffered(texture_readback_minimal_descs);
        } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs(); // in triple-buffered case, must be called exactly once per enqueue
            enqueueReadPixelsTripleBuffered(texture_readback_minimal_descs);
        } else {
            SP_ASSERT(false);
        }

        return SpFuncDataBundle();
    });

    SpFuncComponent->registerFunc("read_pixels", [this](SpFuncDataBundle& args) -> SpFuncDataBundle {
        if (constant_render_state_.buffering_mode_ == ESpBufferingMode::SingleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs();
            return readPixelsSingleBuffered(texture_readback_minimal_descs);
        } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered) {
            return readPixelsDoubleBuffered();
        } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered) {
            return readPixelsTripleBuffered();
        } else {
            SP_ASSERT(false);
            return SpFuncDataBundle();
        }
    });

    //
    // Finalize initialization
    //

    initialized_   = true;
    bIsInitialized = true;

    SetVisibility(true); // enable rendering to texture
}

void USpSceneCaptureComponent2D::Terminate()
{
    if (!IsInitialized()) {
        return;
    }

    //
    // The render thread can still be accessing our state if we registered a scene view extension (whose render-thread
    // callbacks access this component), or if we enqueued asynchronous readback commands (which hold raw pointers
    // into our readback descs). So in these cases, we need to flush before we terminate the scene view extension and
    // destroy our readback descs. Single-buffered mode doesn't need a flush because it flushes after every readback.
    // We also reset our render-thread state before we flush, so it is guaranteed to be reset before we return.
    //

    if (constant_render_state_.need_scene_view_extension_) {
        ENQUEUE_RENDER_COMMAND(SpTerminateDynamicRenderState)(
            [this](FRHICommandListImmediate& rhi_command_list_immediate) -> void {
                SP_ASSERT(dynamic_render_state_rt_.initialized_);
                dynamic_render_state_rt_ = DynamicRenderState_RenderThread(); // also sets initialized_ to false
            });
    }

    if (constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered || constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered || constant_render_state_.need_scene_view_extension_) {
        FlushRenderingCommands();
    }

    //
    // Begin termination
    //

    SetVisibility(false); // disable rendering to texture, doesn't queue any work on the render thread so safe to call after FlushRenderingCommands()

    initialized_   = false;
    bIsInitialized = false;

    //
    // Unregister SpFuncs
    //

    SpFuncComponent->unregisterFunc("enqueue_read_pixels");
    SpFuncComponent->unregisterFunc("read_pixels");

    //
    // Terminate state for measuring "standalone" and "standalone + extra work" frame rates
    //

    if (constant_render_state_.print_frame_time_every_frame_ || constant_render_state_.read_pixels_every_frame_) {
        FCoreDelegates::OnBeginFrame.Remove(begin_frame_handle_);
        begin_frame_handle_.Reset();
    }

    if (constant_render_state_.read_pixels_every_frame_) {
        FCoreDelegates::OnEndFrame.Remove(end_frame_handle_);
        end_frame_handle_.Reset();
    }

    //
    // Terminate state for capturing explicitly at the end of each world tick
    //

    if (constant_render_state_.capture_every_frame_) {
        FSlateThrottleManager::Get().DisableThrottle(false);
        FWorldDelegates::OnWorldTickEnd.Remove(world_tick_end_handle_);
        world_tick_end_handle_.Reset();
    }

    //
    // Terminate path tracer state
    //

    dynamic_path_tracer_state_ = DynamicPathTracerState();

    //
    // Deallocate user scene textures
    //

    if (constant_render_state_.use_shared_memory_) {
        for (auto& [name, texture_readback_desc] : user_scene_texture_readback_descs_) {
            SP_ASSERT(texture_readback_desc.shared_memory_region_);
            SpFuncComponent->unregisterSharedMemoryView(texture_readback_desc.shared_memory_view_);
        }
    }

    user_scene_texture_readback_descs_.clear(); // the blendables we added in Initialize() are removed below when we restore WeightedBlendables

    //
    // Deallocate scene view extension
    //

    if (constant_render_state_.need_scene_view_extension_) {
        SP_ASSERT(scene_view_extension_);
        scene_view_extension_->terminate();
        scene_view_extension_ = nullptr;
    }

    bAlwaysPersistRenderingState = SavedState.bAlwaysPersistRenderingState;

    //
    // Deallocate readback buffers
    //

    texture_readback_desc_.rhi_gpu_texture_readbacks_ = {nullptr, nullptr};

    //
    // Deallocate CPU memory
    //

    if (constant_render_state_.use_shared_memory_) {
        SP_ASSERT(texture_readback_desc_.shared_memory_region_);
        SpFuncComponent->unregisterSharedMemoryView(texture_readback_desc_.shared_memory_view_);
    }

    // reset in-place because texture_readback_desc_ is non-movable and non-copyable
    std::destroy_at(&texture_readback_desc_);
    std::construct_at(&texture_readback_desc_);

    //
    // PrimitiveRenderMode, HiddenActors, ShowOnlyActors, ShowOnlyComponents
    //

    if (constant_render_state_.need_sp_proxy_id_rendering_) {
        ShowOnlyActors.Empty();
        ShowOnlyComponents.Empty();
    }

    proxy_mesh_component_manager_ = nullptr;

    HiddenActors        = SavedState.HiddenActors;
    PrimitiveRenderMode = SavedState.PrimitiveRenderMode;

    //
    // PostProcessSettings
    //

    PostProcessSettings.WeightedBlendables = SavedState.WeightedBlendables; // also removes the blendables we added in Initialize()

    //
    // TextureTarget
    //

    TextureTarget = SavedState.TextureTarget;

    //
    // Finalize termination
    //

    SavedState = FSpSceneCaptureComponent2DSavedState();
    constant_render_state_ = ConstantRenderState();
}

bool USpSceneCaptureComponent2D::IsInitialized() const
{
    return initialized_;
}

TArray<uint64> USpSceneCaptureComponent2D::GetViewStates() // can't be const because GetViewState(...) is non-const
{
    TArray<uint64> view_states;
    for (int32 i = 0; i < ViewStates.Num(); i++) {
        FSceneViewStateInterface* view_state = GetViewState(i);
        view_states.Add(reinterpret_cast<uint64>(view_state));
    }
    return view_states;
}

void USpSceneCaptureComponent2D::RequestPathTracerReset()
{
    SP_ASSERT(IsInitialized());
    FlushRenderingCommands(); // force rendering thread to be fully up-to-date before resetting the path tracer
    dynamic_path_tracer_state_.request_path_tracer_reset_ = true;
}

void USpSceneCaptureComponent2D::RequestSetOfflineRender(bool bOverrideIsOfflineRender, bool bIsOfflineRender)
{
    SP_ASSERT(IsInitialized());
    dynamic_path_tracer_state_.request_override_is_offline_render_ = bOverrideIsOfflineRender;
    dynamic_path_tracer_state_.request_is_offline_render_          = bIsOfflineRender;
}

//
// TSpSceneViewExtension handler interface
//

void USpSceneCaptureComponent2D::setupView(FSceneViewFamily& view_family, FSceneView& view)
{
    const TArray<FEngineShowFlagsSetting>& engine_show_flag_settings = GetShowFlagSettings();

    for (auto& engine_show_flag_setting : engine_show_flag_settings) {

        // Based on Source/Runtime/Engine/Private/GameViewportClient.cpp. If more settings are added here,
        // they must also be added to the showFlagsNeedSceneViewExtension() function below.

        std::string show_flag_name = Unreal::toStdString(engine_show_flag_setting.ShowFlagName);

        if (show_flag_name == "Wireframe" && engine_show_flag_setting.Enabled) {
            // Wireframe color is emissive-only, and mesh-modifying materials do not use material substitution, hence...
            view.DiffuseOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
            view.SpecularOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
        } else if (show_flag_name == "OverrideDiffuseAndSpecular" && engine_show_flag_setting.Enabled) {
            view.DiffuseOverrideParameter = FVector4f(GEngine->LightingOnlyBrightness.R, GEngine->LightingOnlyBrightness.G, GEngine->LightingOnlyBrightness.B, 0.0f);
            view.SpecularOverrideParameter = FVector4f(0.1f, 0.1f, 0.1f, 0.0f);
        } else if (show_flag_name == "LightingOnlyOverride" && engine_show_flag_setting.Enabled) {
            view.DiffuseOverrideParameter = FVector4f(GEngine->LightingOnlyBrightness.R, GEngine->LightingOnlyBrightness.G, GEngine->LightingOnlyBrightness.B, 0.0f);
            view.SpecularOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
        } else if (show_flag_name == "ReflectionOverride" && engine_show_flag_setting.Enabled) {
            view.DiffuseOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
            view.SpecularOverrideParameter = FVector4f(1.0f, 1.0f, 1.0f, 0.0f);
            view.NormalOverrideParameter = FVector4f(0.0f, 0.0f, 1.0f, 0.0f);
            view.RoughnessOverrideParameter = FVector2f(0.0f, 0.0f);
        }

        if (show_flag_name == "Diffuse" && !engine_show_flag_setting.Enabled) {
            view.DiffuseOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
        }

        if (show_flag_name == "Specular" && !engine_show_flag_setting.Enabled) {
            view.SpecularOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
        }
    }

    if (dynamic_path_tracer_state_.request_path_tracer_reset_) {
        view.bForcePathTracerReset = true;
        dynamic_path_tracer_state_.request_path_tracer_reset_ = false;
    }

    if (dynamic_path_tracer_state_.request_override_is_offline_render_) {
        view.bIsOfflineRender = dynamic_path_tracer_state_.request_is_offline_render_;
    }
}

void USpSceneCaptureComponent2D::postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets)
{
    SP_ASSERT(dynamic_render_state_rt_.initialized_);
    SP_ASSERT(view.Family);

    if (constant_render_state_.need_sp_resolve_to_opaque_rendering_) {
        SpResolveToOpaqueRenderer::postRenderBasePassDeferred_RenderThread(graph_builder, view, dynamic_render_state_rt_.sp_resolve_to_opaque_render_state_);
    }

    if (constant_render_state_.need_sp_lighting_only_rendering_) {
        SpLightingOnlyRenderer::postRenderBasePassDeferred_RenderThread(graph_builder, view, dynamic_render_state_rt_.sp_lighting_only_render_state_);
    }

    if (constant_render_state_.need_sp_proxy_id_rendering_) {
        SpProxyIdRenderer::postRenderBasePassDeferred_RenderThread(graph_builder, view, render_targets, dynamic_render_state_rt_.sp_proxy_id_render_state_);
    }
}

void USpSceneCaptureComponent2D::prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs)
{
    SP_ASSERT(dynamic_render_state_rt_.initialized_);

    if (constant_render_state_.need_sp_resolve_to_opaque_rendering_) {
        SpResolveToOpaqueRenderer::prePostProcessPass_RenderThread(graph_builder, view, inputs, dynamic_render_state_rt_.sp_resolve_to_opaque_render_state_);
    }

    if (constant_render_state_.need_sp_proxy_id_rendering_) {
        SpProxyIdRenderer::prePostProcessPass_RenderThread(graph_builder, view, inputs, dynamic_render_state_rt_.sp_proxy_id_render_state_);
    }
}

void USpSceneCaptureComponent2D::postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family)
{
    SP_ASSERT(dynamic_render_state_rt_.initialized_);

    // Copy each active UserSceneTexture's transient render-graph texture into our persistent pooled render target so it
    // can be read back to the CPU later. The view family is a FViewFamilyInfo (a renderer-private type), whose GetSceneTextures()
    // gives us the UserSceneTextures map. That map is keyed by the material's internal output name (FSpUserSceneTextureMaterialDesc::InternalName),
    // whereas our readback desc map is keyed by public name.

    if (!constant_render_state_.user_scene_texture_descs_.empty()) {
        SP_ASSERT(view_family.bIsViewFamilyInfo); // guard the static_cast below
        const FSceneTextures& scene_textures = static_cast<FViewFamilyInfo&>(view_family).GetSceneTextures();

        for (auto& [name, user_scene_texture_desc] : constant_render_state_.user_scene_texture_descs_) {
            SP_ASSERT(user_scene_texture_readback_descs_.contains(name));
            TextureReadbackDesc& texture_readback_desc = user_scene_texture_readback_descs_.at(name);

            SP_ASSERT(scene_textures.UserSceneTextures.Contains(user_scene_texture_desc.internal_name_));
            const TArray<FTransientUserSceneTexture>& transient_user_scene_textures = scene_textures.UserSceneTextures[user_scene_texture_desc.internal_name_];
            const FTransientUserSceneTexture& transient_user_scene_texture          = transient_user_scene_textures[0]; // the engine swaps the most recently written resolution to index 0 in FindOrAddUserSceneTexture()

            // Verify the configured resolution divisor matches the actual transient resource, and that the transient
            // extent is at least the divisor-derived dims we sized our buffers for. The transient can be larger: the
            // engine quantizes the scene-texture extent up to a multiple of 4 (8 under Substrate, possibly more via a
            // suggested divisor) in QuantizeSceneBufferSize(), so the transient is DivideAndRoundUp(quantized extent, ResolutionDivisor).
            // That padding is on the right/bottom; the view still renders into the top-left rect, so copyPixelsFromStagingToCPU_RenderThread()
            // reads back exactly our top-left (width, height) sub-region using the staging row pitch. Checked here
            // every frame, so all buffering modes rely on it.

            SP_ASSERT(transient_user_scene_texture.ResolutionDivisor.X == user_scene_texture_desc.resolution_divisor_width_);
            SP_ASSERT(transient_user_scene_texture.ResolutionDivisor.Y == user_scene_texture_desc.resolution_divisor_height_);
            SP_ASSERT(transient_user_scene_texture.Texture->Desc.Extent.X >= texture_readback_desc.width_);
            SP_ASSERT(transient_user_scene_texture.Texture->Desc.Extent.Y >= texture_readback_desc.height_);
            SP_ASSERT(transient_user_scene_texture.Texture->Desc.Format == PF_FloatRGBA);

            // Extract the transient texture into the desc's persistent pooled render target, leaving it in SRVMask
            // so copyPixelsFromStagingToCPU_RenderThread()'s SRVMask->CopySrc transition is valid on readback. The
            // key already exists (populated in Initialize()) and std::map node addresses are stable, so the address
            // we hand to QueueTextureExtraction() stays valid until graph execution.

            TRefCountPtr<IPooledRenderTarget>* pooled_render_target_ptr = &(texture_readback_desc.pooled_render_target_rt_);
            graph_builder.QueueTextureExtraction(transient_user_scene_texture.Texture, pooled_render_target_ptr, ERHIAccess::SRVMask);
        }
    }

    // Double-buffered staging-to-CPU copy step happens here. Copy each pending staging readback to the CPU and 
    // decrement its pending counter. Triple-buffered staging-to-CPU completes inside its own enqueue command
    // instead.

    if (constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered) {
        if (constant_render_state_.read_pixel_data_) {

            // Gate the staging-to-CPU consume on num_staging_copies_pending_rt_ (bumped on the render thread once the
            // matching EnqueueCopy() executed), not num_readbacks_pending_ (bumped on the game thread at enqueue time),
            // so we never Lock() a staging texture that hasn't been populated yet. num_staging_copies_pending_rt_ <= num_readbacks_pending_
            // always, so when we consume we decrement both: num_staging_copies_pending_rt_ closes the gate, and num_readbacks_pending_
            // releases readPixelsImpl()'s game-thread wait.

            SP_ASSERT(texture_readback_desc_.num_staging_copies_pending_rt_ >= 0);
            if (texture_readback_desc_.num_staging_copies_pending_rt_ > 0) {
                void* dest_ptr = nullptr;
                if (constant_render_state_.use_shared_memory_) {
                    dest_ptr = texture_readback_desc_.shared_memory_view_.data_;
                } else {
                    dest_ptr = texture_readback_desc_.scratchpad_.data();
                }

                FRHIGPUTextureReadback* readback = texture_readback_desc_.rhi_gpu_texture_readbacks_.at(0).get(); // always use index 0 for DoubleBuffered
                SP_ASSERT(readback);

                copyPixelsFromStagingToCPU_RenderThread(readback, dest_ptr, texture_readback_desc_);
                texture_readback_desc_.num_staging_copies_pending_rt_--;
                texture_readback_desc_.num_readbacks_pending_--;
                SP_ASSERT(texture_readback_desc_.num_staging_copies_pending_rt_ >= 0);
                SP_ASSERT(texture_readback_desc_.num_readbacks_pending_ >= 0);
            }

            for (auto& [name, texture_readback_desc] : user_scene_texture_readback_descs_) {
                SP_ASSERT(texture_readback_desc.num_staging_copies_pending_rt_ >= 0);
                if (texture_readback_desc.num_staging_copies_pending_rt_ > 0) {
                    void* dest_ptr = nullptr;
                    if (constant_render_state_.use_shared_memory_) {
                        dest_ptr = texture_readback_desc.shared_memory_view_.data_;
                    } else {
                        dest_ptr = texture_readback_desc.scratchpad_.data();
                    }

                    FRHIGPUTextureReadback* readback = texture_readback_desc.rhi_gpu_texture_readbacks_.at(0).get(); // always use index 0 for DoubleBuffered
                    SP_ASSERT(readback);

                    copyPixelsFromStagingToCPU_RenderThread(readback, dest_ptr, texture_readback_desc);
                    texture_readback_desc.num_staging_copies_pending_rt_--;
                    texture_readback_desc.num_readbacks_pending_--;
                    SP_ASSERT(texture_readback_desc.num_staging_copies_pending_rt_ >= 0);
                    SP_ASSERT(texture_readback_desc.num_readbacks_pending_ >= 0);
                }
            }
        }
    }
}

bool USpSceneCaptureComponent2D::needSceneViewExtension() const
{
    return BufferingMode == ESpBufferingMode::DoubleBuffered || !UserSceneTextureNames.IsEmpty() || showFlagsNeedSceneViewExtension() || needSpResolveToOpaqueRendering() || needSpProxyIdRendering();
}

bool USpSceneCaptureComponent2D::needHitProxyIdRendering() const
{
    return showFlagsNeedHitProxyRendering();
}

bool USpSceneCaptureComponent2D::needSpResolveToOpaqueRendering() const
{
    return bUseSpResolveToOpaqueRendering;
}

bool USpSceneCaptureComponent2D::needSpLightingOnlyRendering() const
{
    return bUseSpLightingOnlyRendering && showFlagsNeedSpLightingOnlyRendering();
}

bool USpSceneCaptureComponent2D::needSpProxyIdRendering() const
{
    return ProxyMeshComponentManagerClass.Get() != nullptr;
}

bool USpSceneCaptureComponent2D::showFlagsNeedSceneViewExtension() const
{
    std::vector<std::string> setting_names_that_need_sve_when_enabled = {"Wireframe", "OverrideDiffuseAndSpecular", "LightingOnlyOverride", "ReflectionOverride", "PathTracing"};
    std::vector<std::string> setting_names_that_need_sve_when_disabled = {"Diffuse", "Specular"};

    std::vector<FEngineShowFlagsSetting> show_flag_settings = Unreal::toStdVector(GetShowFlagSettings());

    return
        Std::any(
            show_flag_settings |
            std::views::filter([](const auto& setting) { return setting.Enabled; }) |
            std::views::transform([](const auto& setting) { return Unreal::toStdString(setting.ShowFlagName); }) |
            std::views::transform([&setting_names_that_need_sve_when_enabled](const auto& name) { return Std::contains(setting_names_that_need_sve_when_enabled, name); })) ||
        Std::any(
            show_flag_settings |
            std::views::filter([](const auto& setting) { return !setting.Enabled; }) |
            std::views::transform([](const auto& setting) { return Unreal::toStdString(setting.ShowFlagName); }) |
            std::views::transform([&setting_names_that_need_sve_when_disabled](const auto& name) { return Std::contains(setting_names_that_need_sve_when_disabled, name); }));
}

bool USpSceneCaptureComponent2D::showFlagsNeedHitProxyRendering() const
{
    std::vector<FEngineShowFlagsSetting> show_flag_settings = Unreal::toStdVector(GetShowFlagSettings());

    return
        Std::any(
            show_flag_settings |
            std::views::filter([](const auto& setting) { return setting.Enabled; }) |
            std::views::transform([](const auto& setting) { return Unreal::toStdString(setting.ShowFlagName) == "HitProxies"; }));
}

bool USpSceneCaptureComponent2D::showFlagsNeedSpLightingOnlyRendering() const
{
    std::vector<FEngineShowFlagsSetting> show_flag_settings = Unreal::toStdVector(GetShowFlagSettings());

    // The path tracer doesn't read the GBuffer or scene depth that SpLightingOnlyRenderer modifies, so we don't need
    // SpLightingOnlyRenderer when path tracing.
    return
        Std::any(
            show_flag_settings |
            std::views::filter([](const auto& setting) { return setting.Enabled; }) |
            std::views::transform([](const auto& setting) { return Unreal::toStdString(setting.ShowFlagName) == "LightingOnlyOverride"; })) &&
        !Std::any(
            show_flag_settings |
            std::views::filter([](const auto& setting) { return setting.Enabled; }) |
            std::views::transform([](const auto& setting) { return Unreal::toStdString(setting.ShowFlagName) == "PathTracing"; }));
}

//
// callbacks
//

void USpSceneCaptureComponent2D::worldTickEndHandler(UWorld* world, ELevelTick level_tick, float delta_seconds)
{
    // When bCaptureEveryFrame is true, USceneCaptureComponent2D::TickComponent(...) adds this component to the engine's
    // deferred capture queue, which is rendered when a viewport for this world begins rendering its view family (see SceneCaptureUpdateDeferredCapturesInternal(...)
    // in Engine/Source/Runtime/Engine/Private/Components/SceneCaptureComponent.cpp). But we can't rely on this
    // behavior. If a game viewport has bDisableWorldRendering set, then it never begins rendering its view family. And
    // editor viewports skip rendering in various situations (e.g., when realtime is disabled, when Slate is throttling,
    // or when the viewport isn't visible; see UEditorEngine::UpdateSingleViewportClient(...) in Engine/Source/Editor/UnrealEd/Private/EditorEngine.cpp).
    // In these cases, the deferred capture would not be rendered. So we skip USceneCaptureComponent2D::TickComponent(...)
    // (see TickComponent(...) above), and we always render the capture explicitly here instead, so the capture is
    // rendered exactly once per world tick. We don't call USceneCaptureComponent::UpdateDeferredCaptures(...) here
    // because it would render and remove every capture in the queue for this world, which could interfere with capture
    // components that aren't managed by SPEAR.

    // We render the capture after the world has finished ticking (i.e., after the game thread state for this frame is
    // final), and before any OnEndFrame handlers execute (i.e., before any readback for this frame is enqueued), which
    // matches when the deferred capture would be rendered. We use OnWorldTickEnd rather than OnWorldPostActorTick
    // because the latter isn't broadcast when the game is paused, but our TickComponent(...) still executes when the
    // game is paused (see bTickEvenWhenPaused above). We don't call CaptureScene() because it emits a warning when bCaptureEveryFrame
    // is true, so we replicate its implementation here. Note that we don't set bSuppressGpuCaptureOrDump = false like CaptureScene()
    // does, because this isn't an explicit capture request.

    SP_ASSERT(constant_render_state_.capture_every_frame_);

    if (world != GetWorld()) {
        return;
    }

    if (world->Scene && IsVisible() && !IsCulledByDetailMode()) {
        world->SendAllEndOfFrameUpdates();
        TUniquePtr<ISceneRenderBuilder> scene_render_builder = ISceneRenderBuilder::Create(world->Scene);
        SP_ASSERT(scene_render_builder);
        UpdateSceneCaptureContents(world->Scene, *scene_render_builder);
        scene_render_builder->Execute();
    }
}

void USpSceneCaptureComponent2D::beginFrameHandler()
{
    if (constant_render_state_.print_frame_time_every_frame_) {
        updateFrameTime();
    }

    if (constant_render_state_.read_pixels_every_frame_) {

        // single-buffered does all its work in endFrameHandler(), so there is nothing to enqueue here
        if (constant_render_state_.buffering_mode_ == ESpBufferingMode::SingleBuffered) {
            return;
        }

        if (constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs();
            enqueueReadPixelsDoubleBuffered(texture_readback_minimal_descs);
        } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs(); // in triple-buffered case, must be called exactly once per enqueue
            enqueueReadPixelsTripleBuffered(texture_readback_minimal_descs);
        } else {
            SP_ASSERT(false);
        }
    }
}

void USpSceneCaptureComponent2D::endFrameHandler()
{
    if (constant_render_state_.read_pixels_every_frame_) {
        if (constant_render_state_.buffering_mode_ == ESpBufferingMode::SingleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs();
            scratchpad_data_bundle_ = readPixelsSingleBuffered(texture_readback_minimal_descs);
        } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered) {
            scratchpad_data_bundle_ = readPixelsDoubleBuffered();
        } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered) {
            scratchpad_data_bundle_ = readPixelsTripleBuffered();
        } else {
            SP_ASSERT(false);
        }
    }
}

//
// single-buffered mode
//

SpFuncDataBundle USpSceneCaptureComponent2D::readPixelsSingleBuffered(std::map<std::string, TextureReadbackMinimalDesc>& texture_readback_minimal_descs)
{
    SP_ASSERT(constant_render_state_.buffering_mode_ == ESpBufferingMode::SingleBuffered);
    SP_ASSERT(IsInitialized());

    SpFuncDataBundle return_values;

    // Build every packed array and resolve its CPU destination pointer into the corresponding minimal desc, then move
    // the whole map into the batched command below.

    for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
        SpPackedArray packed_array = getPackedArray(texture_readback_minimal_desc);
        if (constant_render_state_.read_pixel_data_) {
            texture_readback_minimal_desc.dest_ptr_ = packed_array.view_;
            SP_ASSERT(texture_readback_minimal_desc.dest_ptr_);
        }
        Std::insert(return_values.packed_arrays_, name, std::move(packed_array));
    }

    if (constant_render_state_.read_pixel_data_) {

        // Enqueue every GPU-to-staging copy first, then flush once, then copy every staging buffer to the CPU. The
        // whole batch lives in a single ENQUEUE_RENDER_COMMAND because copyPixelsFromStagingToCPU_RenderThread() blocks
        // on each readback's Lock(), so we can't interleave a Lock() before the one flush that dispatches all the
        // copies. Everything is synchronous (we FlushRenderingCommands() below), so the borrowed readback and src_texture
        // pointers stay valid for the duration of the command, as do the dest_ptrs (which point into the packed arrays
        // we already moved into return_values, whose backing buffers are stable across the move).

        ENQUEUE_RENDER_COMMAND(SpReadPixelsSingleBuffered)(
            [this, texture_readback_minimal_descs = std::move(texture_readback_minimal_descs)](FRHICommandListImmediate& command_list) {
                for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
                    enqueueCopyPixelsFromGPUToStaging_RenderThread(command_list, texture_readback_minimal_desc);
                }
                if (!texture_readback_minimal_descs.empty()) { // may be empty if bReadPrimaryPixelData is disabled and there are no user scene textures
                    command_list.ImmediateFlush(EImmediateFlushType::DispatchToRHIThread);
                }
                for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
                    copyPixelsFromStagingToCPU_RenderThread(texture_readback_minimal_desc.prev_readback_, texture_readback_minimal_desc.dest_ptr_, texture_readback_minimal_desc);
                }
            });

        FlushRenderingCommands();
    }

    return return_values;
}

//
// double-buffered mode
//

void USpSceneCaptureComponent2D::enqueueReadPixelsDoubleBuffered(std::map<std::string, TextureReadbackMinimalDesc>& texture_readback_minimal_descs)
{
    SP_ASSERT(constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered);
    SP_ASSERT(IsInitialized());

    if (constant_render_state_.read_pixel_data_) {

        // Increment the pending counter for every texture (decremented later on the render thread in postRenderViewFamily_RenderThread(),
        // waited on in readPixelsImpl()). num_readbacks_pending_ points at the persistent desc's counter, since the
        // minimal descs are transient.

        for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
            SP_ASSERT(texture_readback_minimal_desc.num_readbacks_pending_ptr_);
            SP_ASSERT(*texture_readback_minimal_desc.num_readbacks_pending_ptr_ >= 0);
            (*texture_readback_minimal_desc.num_readbacks_pending_ptr_)++;
        }

        // Enqueue every GPU-to-staging copy in a single command, then do a single flush. This command is async, so each
        // source texture must stay valid until it runs. For the main texture, TextureTarget keeps its source alive for
        // its lifetime. For a user scene texture, the minimal desc holds a pointer to the persistent desc's pooled_render_target_rt_,
        // which enqueueCopyPixelsFromGPUToStaging_RenderThread() copies into a local reference to keep the source alive
        // through EnqueueCopy(). The staging-to-CPU copy and the matching pending-counter decrement happen later in postRenderViewFamily_RenderThread().

        ENQUEUE_RENDER_COMMAND(SpEnqueueReadPixelsDoubleBuffered)(
            [this, texture_readback_minimal_descs = std::move(texture_readback_minimal_descs)](FRHICommandListImmediate& command_list) {
                for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
                    enqueueCopyPixelsFromGPUToStaging_RenderThread(command_list, texture_readback_minimal_desc);

                    // The staging texture is now populated, so the staging-to-CPU consume in postRenderViewFamily_RenderThread()
                    // is safe. Bump the render-thread consume gate here (not on the game thread) so a postRenderViewFamily
                    // callback that fires before this command executes cannot Lock() an empty slot (see num_staging_copies_pending_rt_).

                    SP_ASSERT(texture_readback_minimal_desc.num_staging_copies_pending_ptr_);
                    SP_ASSERT(*texture_readback_minimal_desc.num_staging_copies_pending_ptr_ >= 0);
                    (*texture_readback_minimal_desc.num_staging_copies_pending_ptr_)++;
                }
                if (!texture_readback_minimal_descs.empty()) { // may be empty if bReadPrimaryPixelData is disabled and there are no user scene textures
                    command_list.ImmediateFlush(EImmediateFlushType::DispatchToRHIThread);
                }
            });
    }
}

SpFuncDataBundle USpSceneCaptureComponent2D::readPixelsDoubleBuffered()
{
    SP_ASSERT(constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered);
    SP_ASSERT(IsInitialized());

    // Wait for and read back the CPU-side data for the main texture and every user scene texture. The staging-to-CPU
    // copy already happened on the render thread (in postRenderViewFamily_RenderThread()), so we just read the
    // persistent descs' buffers here; readPixelsImpl() spin-waits on each pending counter first. The main texture is
    // omitted entirely when bReadPrimaryPixelData is disabled, matching the descs assembled in requestUpdateAndGetTextureReadbackMinimalDescs().

    SpFuncDataBundle return_values;
    if (constant_render_state_.read_primary_pixel_data_) {
        Std::insert(return_values.packed_arrays_, "data", readPixelsImpl(texture_readback_desc_));
    }
    for (auto& [name, texture_readback_desc] : user_scene_texture_readback_descs_) {
        Std::insert(return_values.packed_arrays_, name, readPixelsImpl(texture_readback_desc));
    }
    return return_values;
}

//
// triple-buffered mode
//

void USpSceneCaptureComponent2D::enqueueReadPixelsTripleBuffered(std::map<std::string, TextureReadbackMinimalDesc>& texture_readback_minimal_descs)
{
    SP_ASSERT(constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered);
    SP_ASSERT(IsInitialized());

    if (constant_render_state_.read_pixel_data_) {

        // A non-null prev_readback_ means this texture wrote a readback on a previous frame that is now ready to copy
        // back this frame (i.e. it has been primed; requestUpdateAndGetTextureReadbackMinimalDescs() resolves this).
        // Increment the pending counter for exactly those textures; the matching decrement happens in the command below.
        // num_readbacks_pending_ points at the persistent desc's counter, since the minimal descs are transient.

        for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
            if (texture_readback_minimal_desc.prev_readback_) {
                SP_ASSERT(texture_readback_minimal_desc.num_readbacks_pending_ptr_);
                SP_ASSERT(*texture_readback_minimal_desc.num_readbacks_pending_ptr_ >= 0);
                (*texture_readback_minimal_desc.num_readbacks_pending_ptr_)++;
            }
        }

        // Enqueue every GPU-to-staging copy (into current_readback_) in a single command, do a single flush, then copy
        // every previous frame's staging buffer (prev_readback_) to the CPU and decrement its pending counter. The
        // whole batch lives in one command because copyPixelsFromStagingToCPU_RenderThread() blocks on Lock(), so we
        // can't interleave a Lock() before the one flush that dispatches all the copies. This command is async, so each
        // source texture must stay valid until it runs. For the main texture, TextureTarget keeps its source alive for
        // its lifetime. For a user scene texture, the minimal desc holds a pointer to the persistent desc's pooled_render_target_rt_,
        // which enqueueCopyPixelsFromGPUToStaging_RenderThread() copies into a local reference to keep the source alive
        // through EnqueueCopy().

        ENQUEUE_RENDER_COMMAND(SpEnqueueReadPixelsTripleBuffered)(
            [this, texture_readback_minimal_descs = std::move(texture_readback_minimal_descs)](FRHICommandListImmediate& command_list) {
                for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
                    enqueueCopyPixelsFromGPUToStaging_RenderThread(command_list, texture_readback_minimal_desc);
                }
                if (!texture_readback_minimal_descs.empty()) { // may be empty if bReadPrimaryPixelData is disabled and there are no user scene textures
                    command_list.ImmediateFlush(EImmediateFlushType::DispatchToRHIThread);
                }
                for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
                    if (texture_readback_minimal_desc.prev_readback_) {
                        copyPixelsFromStagingToCPU_RenderThread(texture_readback_minimal_desc.prev_readback_, texture_readback_minimal_desc.dest_ptr_, texture_readback_minimal_desc);
                        SP_ASSERT(texture_readback_minimal_desc.num_readbacks_pending_ptr_);
                        (*texture_readback_minimal_desc.num_readbacks_pending_ptr_)--;
                        SP_ASSERT(*texture_readback_minimal_desc.num_readbacks_pending_ptr_ >= 0);
                    }
                }
            });
    }
}

SpFuncDataBundle USpSceneCaptureComponent2D::readPixelsTripleBuffered()
{
    SP_ASSERT(constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered);
    SP_ASSERT(IsInitialized());

    // Wait for and read back the CPU-side data for the main texture and every user scene texture. The staging-to-CPU
    // copy already happened on the render thread (inside the enqueue command, see enqueueReadPixelsTripleBuffered()),
    // so we just read the persistent descs' buffers here; readPixelsImpl() spin-waits on each pending counter first.
    // The main texture is omitted entirely when bReadPrimaryPixelData is disabled, matching the descs assembled in requestUpdateAndGetTextureReadbackMinimalDescs().

    SpFuncDataBundle return_values;
    if (constant_render_state_.read_primary_pixel_data_) {
        Std::insert(return_values.packed_arrays_, "data", readPixelsImpl(texture_readback_desc_));
    }
    for (auto& [name, texture_readback_desc] : user_scene_texture_readback_descs_) {
        Std::insert(return_values.packed_arrays_, name, readPixelsImpl(texture_readback_desc));
    }
    return return_values;
}

//
// game thread helpers
//

std::map<std::string, USpSceneCaptureComponent2D::TextureReadbackMinimalDesc> USpSceneCaptureComponent2D::requestUpdateAndGetTextureReadbackMinimalDescs()
{
    SP_ASSERT(IsInitialized());

    // Assemble a TextureReadbackMinimalDesc for the main texture and every active user scene texture, keyed by public
    // name, so a single batched render command can process all of them. Used by every buffering mode: single-buffered
    // readback (readPixelsSingleBuffered), double-buffered enqueue (enqueueReadPixelsDoubleBuffered), and
    // triple-buffered enqueue (enqueueReadPixelsTripleBuffered).

    // The current/prev readback pointers are resolved per buffering mode by requestSwapRHIGPUTextureReadbacks(). For
    // triple-buffered that advances the per-desc ring-buffer state (readback_enqueue_index_gt_/readback_primed_gt_), so this
    // function must be called exactly once per enqueue.

    // We record only a stable source handle for each desc (the render target resource for the main texture; the
    // address of pooled_render_target_rt_ for a user scene texture) and never resolve the live source texture here. The
    // render thread resolves it (see enqueueCopyPixelsFromGPUToStaging_RenderThread). This is what lets us avoid an
    // unsynchronized game-thread read of pooled_render_target_rt_, which the render thread reassigns every frame.

    std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs;

    // main texture: record the stable resource pointer (its GetRenderTargetTexture() is resolved later on the render thread).
    if (constant_render_state_.read_primary_pixel_data_) {
        FTextureRenderTargetResource* render_target_resource_ptr = TextureTarget->GameThread_GetRenderTargetResource();
        SP_ASSERT(render_target_resource_ptr);
        auto [current_readback, prev_readback] = requestSwapRHIGPUTextureReadbacks(texture_readback_desc_);
        TextureReadbackMinimalDesc texture_readback_minimal_desc = getTextureReadbackMinimalDesc(texture_readback_desc_, current_readback, prev_readback, render_target_resource_ptr, nullptr);
        Std::insert(texture_readback_minimal_descs, "data", std::move(texture_readback_minimal_desc));
    }

    // user scene textures: record the address of pooled_render_target_rt_ (its GetRHI() is resolved later on the render thread)
    for (auto& [name, texture_readback_desc] : user_scene_texture_readback_descs_) {
        TRefCountPtr<IPooledRenderTarget>* pooled_render_target_ptr = &(texture_readback_desc.pooled_render_target_rt_);
        auto [current_readback, prev_readback] = requestSwapRHIGPUTextureReadbacks(texture_readback_desc);
        TextureReadbackMinimalDesc texture_readback_minimal_desc = getTextureReadbackMinimalDesc(texture_readback_desc, current_readback, prev_readback, nullptr, pooled_render_target_ptr);
        Std::insert(texture_readback_minimal_descs, name, std::move(texture_readback_minimal_desc));
    }

    return texture_readback_minimal_descs;
}

std::pair<FRHIGPUTextureReadback*, FRHIGPUTextureReadback*> USpSceneCaptureComponent2D::requestSwapRHIGPUTextureReadbacks(TextureReadbackDesc& texture_readback_desc)
{
    // Resolve this frame's {current, prev} readback pointers according to the buffering mode. current_readback_ is the
    // GPU-to-staging target; prev_readback_ is the in-command staging-to-CPU source, or null if there is no in-command
    // copy this frame. For triple-buffered this advances the per-desc ring-buffer state, so it must be called exactly
    // once per enqueue.

    if (constant_render_state_.buffering_mode_ == ESpBufferingMode::SingleBuffered) {
        FRHIGPUTextureReadback* readback = texture_readback_desc.rhi_gpu_texture_readbacks_.at(0).get();
        return {readback, readback}; // single-buffered enqueues into and copies from the same readback
    } else if (constant_render_state_.buffering_mode_ == ESpBufferingMode::DoubleBuffered) {
        return {texture_readback_desc.rhi_gpu_texture_readbacks_.at(0).get(), nullptr}; // double-buffered has no in-command copy (it copies later in postRenderViewFamily_RenderThread)
    } else {
        SP_ASSERT(constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered);
        int current_index = texture_readback_desc.readback_enqueue_index_gt_;
        int prev_index = (current_index + 1) % 2;
        FRHIGPUTextureReadback* current_readback = texture_readback_desc.rhi_gpu_texture_readbacks_.at(current_index).get();
        FRHIGPUTextureReadback* prev_readback = nullptr;
        if (texture_readback_desc.readback_primed_gt_) {
            prev_readback = texture_readback_desc.rhi_gpu_texture_readbacks_.at(prev_index).get(); // copy from the readback we wrote last frame
        }
        texture_readback_desc.readback_enqueue_index_gt_ = prev_index; // advance the ring buffer
        texture_readback_desc.readback_primed_gt_ = true;
        return {current_readback, prev_readback};
    }
}

USpSceneCaptureComponent2D::TextureReadbackMinimalDesc USpSceneCaptureComponent2D::getTextureReadbackMinimalDesc(
    TextureReadbackDesc& texture_readback_desc,
    FRHIGPUTextureReadback* current_readback,
    FRHIGPUTextureReadback* prev_readback,
    FTextureRenderTargetResource* render_target_resource_ptr,
    TRefCountPtr<IPooledRenderTarget>* pooled_render_target_ptr) const
{
    SP_ASSERT(IsInitialized());
    SP_ASSERT(current_readback);

    // Exactly one source handle must be set: the render target resource for the main texture, or the address of a user
    // scene texture's pooled_render_target_rt_. The render thread later resolves whichever one is set to a live FRHITexture
    // (see enqueueCopyPixelsFromGPUToStaging_RenderThread).

    SP_ASSERT(render_target_resource_ptr || pooled_render_target_ptr); // at least one handle is set
    if (render_target_resource_ptr) {
        SP_ASSERT(!pooled_render_target_ptr); // mutually exclusive with the user-scene-texture handle
    }
    if (pooled_render_target_ptr) {
        SP_ASSERT(!render_target_resource_ptr); // mutually exclusive with the main-texture handle
    }

    TextureReadbackMinimalDesc texture_readback_minimal_desc;
    texture_readback_minimal_desc.width_                          = texture_readback_desc.width_;
    texture_readback_minimal_desc.height_                         = texture_readback_desc.height_;
    texture_readback_minimal_desc.num_channels_per_pixel_         = texture_readback_desc.num_channels_per_pixel_;
    texture_readback_minimal_desc.channel_data_type_              = texture_readback_desc.channel_data_type_;
    texture_readback_minimal_desc.shared_memory_view_             = texture_readback_desc.shared_memory_view_;
    texture_readback_minimal_desc.current_readback_               = current_readback;
    texture_readback_minimal_desc.prev_readback_                  = prev_readback;
    texture_readback_minimal_desc.num_readbacks_pending_ptr_      = &texture_readback_desc.num_readbacks_pending_;
    texture_readback_minimal_desc.num_staging_copies_pending_ptr_ = &texture_readback_desc.num_staging_copies_pending_rt_;
    texture_readback_minimal_desc.render_target_resource_ptr_     = render_target_resource_ptr;
    texture_readback_minimal_desc.pooled_render_target_ptr_       = pooled_render_target_ptr;

    // Destination for the in-command staging-to-CPU copy. Only triple-buffered resolves it here (to the persistent
    // shared-memory or scratchpad buffer that readPixelsImpl() later returns). Single-buffered mode resolves its own
    // destination (the returned packed array's buffer) in readPixelsSingleBuffered(), and double-buffered copies
    // later in postRenderViewFamily_RenderThread(), so it never uses dest_ptr_.

    if (constant_render_state_.buffering_mode_ == ESpBufferingMode::TripleBuffered) {
        if (constant_render_state_.use_shared_memory_) {
            texture_readback_minimal_desc.dest_ptr_ = texture_readback_desc.shared_memory_view_.data_;
        } else {
            texture_readback_minimal_desc.dest_ptr_ = texture_readback_desc.scratchpad_.data();
        }
    }

    return texture_readback_minimal_desc;
}

SpPackedArray USpSceneCaptureComponent2D::getPackedArray(const TextureReadbackDescBase& texture_readback_desc_base) const
{
    SP_ASSERT(IsInitialized());
    SP_ASSERT(texture_readback_desc_base.width_ >= 0);
    SP_ASSERT(texture_readback_desc_base.height_ >= 0);

    int32 width                       = texture_readback_desc_base.width_;
    int32 height                      = texture_readback_desc_base.height_;
    int32 num_channels_per_pixel      = texture_readback_desc_base.num_channels_per_pixel_;
    SpArrayDataType channel_data_type = texture_readback_desc_base.channel_data_type_;
    uint64_t num_bytes                = height*width*num_channels_per_pixel*SpArrayDataTypeUtils::getSizeOf(channel_data_type);

    SpPackedArray packed_array;
    packed_array.shape_     = {static_cast<uint64_t>(height), static_cast<uint64_t>(width), static_cast<uint64_t>(num_channels_per_pixel)}; // explicit cast needed on Windows
    packed_array.data_type_ = channel_data_type;

    if (constant_render_state_.use_shared_memory_) {
        packed_array.view_                      = texture_readback_desc_base.shared_memory_view_.data_;
        packed_array.data_source_               = SpArrayDataSource::Shared;
        packed_array.shared_memory_name_        = texture_readback_desc_base.shared_memory_view_.name_;
        packed_array.shared_memory_usage_flags_ = texture_readback_desc_base.shared_memory_view_.usage_flags_;
    } else {
        Std::resizeUninitialized(packed_array.data_, num_bytes);
        packed_array.view_        = packed_array.data_.data();
        packed_array.data_source_ = SpArrayDataSource::Internal;
    }

    return packed_array;
}

SpPackedArray USpSceneCaptureComponent2D::readPixelsImpl(const TextureReadbackDesc& texture_readback_desc) const
{
    SP_ASSERT(IsInitialized());

    if (constant_render_state_.read_pixel_data_) {
        SP_ASSERT(texture_readback_desc.num_readbacks_pending_ >= 0);
        int64_t spin_wait_iterations = 0;
        while (texture_readback_desc.num_readbacks_pending_ > 0) {
            spin_wait_iterations++;
            if (spin_wait_iterations % (100*1000*1000) == 0) {
                SP_LOG("ERROR: Spin wait in readPixelsImpl() appears to be deadlocked.");
                SP_ASSERT(false);
            }
        }
        if (bPrintReadbackSpinWaitInfo && spin_wait_iterations > 0) {
            SP_LOG("WARNING: Readback spin-waited for ", spin_wait_iterations, " iterations in readPixelsImpl().");
        }
    }

    SpPackedArray packed_array = getPackedArray(texture_readback_desc);

    if (!constant_render_state_.use_shared_memory_ && constant_render_state_.read_pixel_data_) {
        uint64_t num_bytes = texture_readback_desc.height_*texture_readback_desc.width_*texture_readback_desc.num_channels_per_pixel_*SpArrayDataTypeUtils::getSizeOf(texture_readback_desc.channel_data_type_);
        std::memcpy(packed_array.data_.data(), texture_readback_desc.scratchpad_.data(), num_bytes);
    }

    return packed_array;
}

//
// render thread helpers
//

void USpSceneCaptureComponent2D::enqueueCopyPixelsFromGPUToStaging_RenderThread(FRHICommandListImmediate& command_list, const TextureReadbackMinimalDesc& texture_readback_minimal_desc) const
{
    SP_ASSERT(texture_readback_minimal_desc.current_readback_);

    // Resolve the live source texture from the stable handle the game thread recorded. Exactly one handle is set: the
    // render target resource for the main texture, or a pointer to the persistent desc's pooled_render_target_rt_ for a
    // user scene texture. Both accessors return render-thread-side RHI, so this is the correct thread to call them on.

    FRHITexture* src_texture = nullptr;
    TRefCountPtr<IPooledRenderTarget> pooled_render_target; // keeps a user scene texture's source alive through EnqueueCopy

    SP_ASSERT(texture_readback_minimal_desc.render_target_resource_ptr_ || texture_readback_minimal_desc.pooled_render_target_ptr_); // at least one handle is set
    if (texture_readback_minimal_desc.render_target_resource_ptr_) {           // main texture
        SP_ASSERT(!texture_readback_minimal_desc.pooled_render_target_ptr_);   // mutually exclusive with the user-scene-texture handle
        src_texture = texture_readback_minimal_desc.render_target_resource_ptr_->GetRenderTargetTexture();
    }
    if (texture_readback_minimal_desc.pooled_render_target_ptr_) {             // user scene texture
        SP_ASSERT(!texture_readback_minimal_desc.render_target_resource_ptr_); // mutually exclusive with the main-texture handle
        pooled_render_target = *texture_readback_minimal_desc.pooled_render_target_ptr_;
        SP_ASSERT(pooled_render_target);
        src_texture = pooled_render_target->GetRHI();
    }

    SP_ASSERT(src_texture);

    command_list.Transition(FRHITransitionInfo(src_texture, ERHIAccess::SRVMask, ERHIAccess::CopySrc));
    texture_readback_minimal_desc.current_readback_->EnqueueCopy(command_list, src_texture);
}

void USpSceneCaptureComponent2D::copyPixelsFromStagingToCPU_RenderThread(FRHIGPUTextureReadback* readback, void* dest_ptr, const TextureReadbackDescBase& texture_readback_desc_base) const
{
    SP_ASSERT(readback);
    SP_ASSERT(dest_ptr);

    int32 width                       = texture_readback_desc_base.width_;
    int32 height                      = texture_readback_desc_base.height_;
    int32 num_channels_per_pixel      = texture_readback_desc_base.num_channels_per_pixel_;
    SpArrayDataType channel_data_type = texture_readback_desc_base.channel_data_type_;

    uint64_t num_bytes      = height*width*num_channels_per_pixel*SpArrayDataTypeUtils::getSizeOf(channel_data_type);
    int32_t bytes_per_pixel = num_channels_per_pixel*SpArrayDataTypeUtils::getSizeOf(channel_data_type);
    int32_t row_bytes       = width*bytes_per_pixel;

    // Lock() blocks internally until the readback is GPU-complete before mapping (e.g., on Metal RHIMapStagingSurface()
    // does SubmitAndBlockUntilGPUIdle() + a CPU wait on the fence), so the mapped pointer is always valid data and we
    // do not need any RT-side readiness wait here. Lock() returns null only if the readback's staging texture was never
    // populated by EnqueueCopy(); callers must guarantee the matching EnqueueCopy() has executed on the render thread
    // before we reach here. That ordering is enforced by the render-thread consume gate (num_staging_copies_pending_rt_)
    // in postRenderViewFamily_RenderThread() for DoubleBuffered, and by construction in enqueueReadPixelsTripleBuffered()
    // and readPixelsSingleBuffered(), where the EnqueueCopy() and this copy run in the same command.

    int32 row_pitch_in_pixels = 0;
    void* src_ptr             = readback->Lock(row_pitch_in_pixels);
    SP_ASSERT(src_ptr);
    SP_ASSERT(row_pitch_in_pixels >= width);

    int32_t src_row_pitch_bytes = row_pitch_in_pixels*bytes_per_pixel;

    if (src_row_pitch_bytes == row_bytes) {
        std::memcpy(dest_ptr, src_ptr, num_bytes);
    } else {
        uint8_t* src = static_cast<uint8_t*>(src_ptr);
        uint8_t* dst = static_cast<uint8_t*>(dest_ptr);
        for (int32_t y = 0; y < height; y++) {
            std::memcpy(dst + y*row_bytes, src + y*src_row_pitch_bytes, row_bytes);
        }
    }

    readback->Unlock();
}

//
// miscellaneous helpers
//

void USpSceneCaptureComponent2D::updateFrameTime()
{
    std::chrono::time_point current_time_point = std::chrono::high_resolution_clock::now();
    double time_delta_seconds                  = std::chrono::duration<double>(current_time_point - previous_time_point_).count();
    previous_time_deltas_.push_back(time_delta_seconds);
    previous_time_point_ = current_time_point;

    frame_index_++;
    int num_samples_per_print_statement = 100;
    if (frame_index_ % num_samples_per_print_statement == 0) {
        double time_delta_average_seconds = std::accumulate(previous_time_deltas_.begin(), previous_time_deltas_.end(), 0.0) / previous_time_deltas_.size();
        SP_LOG("Time delta (milliseconds): ", 1000.0*time_delta_average_seconds, " (", 1.0/time_delta_average_seconds, " frames per second)");
        frame_index_ = 0;
    }
}
