//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpSceneCaptureComponent2D.h"

#include <stdint.h> // uint64_t

#include <chrono>
#include <cstring> // std::memcpy
#include <memory>  // std::construct_at, std::destroy_at, std::make_unique
#include <numeric> // std::accumulate
#include <ranges>  // std::views::filter, std::views::transform
#include <utility> // std::move, std::pair, std::swap

#include <Application/ThrottleManager.h> // FSlateThrottleManager
#include <Camera/CameraTypes.h>          // ECameraProjectionMode
#include <CanvasTypes.h>                 // FCanvas
#include <Components/PrimitiveComponent.h>
#include <Components/SceneCaptureComponent.h>
#include <Components/SceneCaptureComponent2D.h>
#include <Containers/Array.h>
#include <CoreGlobals.h>                 // GFrameCounter, GIsEditor, GNearClippingPlane
#include <Delegates/IDelegateInstance.h> // FDelegateHandle
#include <Engine/Engine.h>               // GEngine
#include <Engine/EngineBaseTypes.h>      // ELevelTick
#include <Engine/World.h>                // FWorldDelegates, UWorld
#include <EngineDefines.h>               // UE_FLOAT_HUGE_DISTANCE
#include <EngineModule.h>                // GetRendererModule
#include <GameFramework/Actor.h>
#include <GameFramework/WorldSettings.h>
#include <HAL/IConsoleManager.h>         // IConsoleManager, IConsoleVariable
#include <Interfaces/Interface_PostProcessVolume.h>
#include <LegacyScreenPercentageDriver.h>
#include <Math/Color.h>                  // FLinearColor
#include <Math/OrthoMatrix.h>            // FReversedZOrthoMatrix
#include <Math/PerspectiveMatrix.h>      // FReversedZPerspectiveMatrix
#include <Math/UnrealMathUtility.h>      // FMath
#include <RenderGraphBuilder.h>          // FRDGTextureRef
#include <RendererInterface.h>           // FPooledRenderTargetDesc, IPooledRenderTarget
#include <RenderingThread.h>             // ENQUEUE_RENDER_COMMAND, FlushRenderingCommands
#include <RHICommandList.h>              // EImmediateFlushType, ERHIAccess, FRHICommandListImmediate, FRHITexture, FRHITransitionInfo
#include <SceneInterface.h>
#include <SceneManagement.h>             // FSceneViewStateInterface
#include <SceneTextures.h>               // FSceneTextures, FTransientUserSceneTexture
#include <SceneView.h>                   // FSceneView, FSceneViewFamily, FSceneViewFamilyContext, FSceneViewInitOptions
#include <SceneViewExtension.h>          // FAutoRegister, FSceneViewExtensionBase, FSceneViewExtensions
#include <Templates/RefCounting.h>       // TRefCountPtr
#include <Templates/SharedPointer.h>     // TSharedPtr
#include <TextureResource.h>             // FTextureRenderTargetResource
#include <UObject/UObjectGlobals.h>      // NewObject

// private headers need custom include paths in SpModuleRules.Build.cs
#include <SceneRendering.h> // FViewFamilyInfo

#include "SpCore/Assert.h"
#include "SpCore/Boost.h"
#include "SpCore/Log.h"
#include "SpCore/SharedMemory.h"
#include "SpCore/SpArray.h"
#include "SpCore/SpFuncComponent.h"
#include "SpCore/SpProxyMeshComponentManager.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

class UMaterialInterface;

// See USpSceneCaptureComponent2D::Initialize() for details.
static int hair_strands_write_gbuffer_data_ref_count   = 0;
static int hair_strands_write_gbuffer_data_saved_value = 0;

FSpSceneViewExtensionBase::FSpSceneViewExtensionBase(const FAutoRegister& auto_register) : FSceneViewExtensionBase(auto_register)
{
    SP_LOG_CURRENT_FUNCTION();
}

FSpSceneViewExtensionBase::~FSpSceneViewExtensionBase()
{
    SP_LOG_CURRENT_FUNCTION();
}

bool FSpSceneViewExtensionBase::IsActiveThisFrame_Internal(const FSceneViewExtensionContext& context) const
{
    // It is possible for an FSceneViewExtensionBase instance to outlive its owning component if IsActiveThisFrame_Internal(...)
    // returns true, so we return false after the owning component has called terminate().
    return component_ != nullptr;
}

void FSpSceneViewExtensionBase::SetupViewFamily(FSceneViewFamily& in_view_family)
{
    if (shouldHandleViewFamily(&in_view_family)) {
        setupViewFamily(in_view_family);
    }
}

void FSpSceneViewExtensionBase::SetupView(FSceneViewFamily& in_view_family, FSceneView& in_view)
{
    if (shouldHandleView(&in_view_family, &in_view)) {
        setupView(in_view_family, in_view);
    }
}

void FSpSceneViewExtensionBase::BeginRenderViewFamily(FSceneViewFamily& in_view_family)
{
    if (shouldHandleViewFamily(&in_view_family)) {
        beginRenderViewFamily(in_view_family);
    }
}

void FSpSceneViewExtensionBase::PostRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& in_view_family)
{
    if (shouldHandleViewFamily(&in_view_family)) {
        postRenderViewFamily_RenderThread(graph_builder, in_view_family);
    }
}

bool FSpSceneViewExtensionBase::shouldHandleViewFamily(const FSceneViewFamily* view_family) const
{
    if (!component_) {
        return false;
    }

    SP_ASSERT(view_family);
    for (int i = 0; i < view_family->Views.Num(); i++) {
        const FSceneView* view = view_family->Views[i];
        if (shouldHandleView(view_family, view)) {
            return true;
        }
    }
    return false;
}

bool FSpSceneViewExtensionBase::shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const
{
    SP_ASSERT(view_family);
    SP_ASSERT(view);

    if (!component_) {
        return false;
    }

    FSceneViewStateInterface* view_state = view->State;
    if (!view_state) {
        return false;
    }

    int32 view_state_key = view->State->GetViewKey();

    for (int32 i = 0; i < getComponent()->getViewStates().Num(); i++) {
        FSceneViewStateInterface* component_view_state = getComponent()->GetViewState(i);
        if (component_view_state) {
            int32 component_view_state_key = component_view_state->GetViewKey();
            if (component_view_state_key > 0 && view_state_key > 0) { // compare keys if they're both valid
                if (component_view_state_key == view_state_key) {
                    return true;
                }
            } else { // otherwise compare pointers as a fallback to handle the case where one or both keys haven't been initialized yet
                if (component_view_state == view_state) {
                    return true;
                }
            }
        }
    }

    return false;
}

FSpSceneViewExtension::FSpSceneViewExtension(const FAutoRegister& auto_register) : FSpSceneViewExtensionBase(auto_register)
{
    SP_LOG_CURRENT_FUNCTION();
}

FSpSceneViewExtension::~FSpSceneViewExtension()
{
    SP_LOG_CURRENT_FUNCTION();
}

void FSpSceneViewExtension::setupView(FSceneViewFamily& view_family, FSceneView& view)
{
    getComponent()->setupView(view_family, view);
}

void FSpSceneViewExtension::postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family)
{
    getComponent()->postRenderViewFamily_RenderThread(graph_builder, view_family);
}

USpSceneCaptureComponent2D::USpSceneCaptureComponent2D()
{
    SpFuncComponent = UnrealUtils::createSceneComponentInsideOwnerConstructor<USpFuncComponent>(this, "sp_func_component");
    SP_ASSERT(SpFuncComponent);

    // we want to be able to capture the scene even when the game is paused; note that we don't set
    // PrimaryActorTick.TickGroup because we don't want to interfere with when the base class component
    // gets ticked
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

void USpSceneCaptureComponent2D::UpdateSceneCaptureContents(FSceneInterface* scene)
{
    // Every capture path calls this function, i.e., USceneCaptureComponent2D::CaptureScene(), the engine's deferred
    // capture queue (see USceneCaptureComponent::UpdateDeferredCaptures(...) in Engine/Source/Runtime/Engine/Private/Components/SceneCaptureComponent.cpp),
    // and our worldTickEndHandler(...), so we dispatch to our hit proxy pass here (see renderHitProxies(...) below).

    if (IsInitialized() && showFlagsNeedHitProxyRendering()) {
        #if WITH_EDITOR // defined in an auto-generated header
            renderHitProxies(scene);
        #else
            SP_ASSERT(false);
        #endif
    } else {

        // See the comment above bUseScenePostProcessVolumes in SpSceneCaptureComponent2D.h. The engine blends
        // the world's post-process volumes into our view by iterating over UWorld::PostProcessVolumes (see UWorld::AddPostProcessingSettings(...)
        // in Engine/Source/Runtime/Engine/Private/World.cpp). This happens synchronously on the game thread inside
        // USceneCaptureComponent2D::UpdateSceneCaptureContents(...) (see SetupViewFamilyForSceneCapture(...) in
        // Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp), so we temporarily empty the array.

        UWorld* world = GetWorld();
        SP_ASSERT(world);
        TArray<IInterface_PostProcessVolume*> post_process_volumes;
        if (!bUseScenePostProcessVolumes) {
            std::swap(post_process_volumes, world->PostProcessVolumes);
        }

        USceneCaptureComponent2D::UpdateSceneCaptureContents(scene);

        if (!bUseScenePostProcessVolumes) {
            SP_ASSERT(world->PostProcessVolumes.IsEmpty());
            std::swap(post_process_volumes, world->PostProcessVolumes);
        }
    }
}

void USpSceneCaptureComponent2D::Initialize()
{
    if (IsInitialized()) {
        return;
    }

    // Orthographic tiling renders one tile per frame, and advancing to the next tile is implemented in
    // USceneCaptureComponent2D::TickComponent(...), which we skip (see TickComponent(...) above).
    if (ProjectionType == ECameraProjectionMode::Orthographic) {
        SP_ASSERT(!GetEnableOrthographicTiling());
    }

    // When the HitProxies show flag is enabled, we render a hit proxy pass ourselves after calling USceneCaptureComponent2D::UpdateSceneCaptureContents(...)
    // (see renderHitProxies(...) below). This pass overwrites the render target, doesn't execute any scene
    // view extension callbacks, and it always renders the raw hit proxy IDs as 8-bit BGRA values, so we
    // validate the relevant component state here. We validate the render target state after creating the
    // render target below.
    if (showFlagsNeedHitProxyRendering()) {
        SP_ASSERT(GIsEditor); // hit proxies are only allocated in the editor, see FScene::RequiresHitProxies() in Engine/Source/Runtime/Renderer/Private/RendererScene.cpp
        SP_ASSERT(BufferingMode != ESpBufferingMode::DoubleBuffered);
        SP_ASSERT(UserSceneTextureNames.Num() == 0);
        SP_ASSERT(!Material);
        SP_ASSERT(!ProxyMeshComponentManagerClass);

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

    // Save the user's state that we modify below, so Terminate() can restore it exactly.
    SavedTextureTarget = TextureTarget;

    TextureTarget = NewObject<UTextureRenderTarget2D>(this);
    SP_ASSERT(TextureTarget);

    // The clear color is copied into the render target resource when it is created in InitAutoFormat(...), so we need
    // to set it before calling InitAutoFormat(...).
    if (ProxyMeshComponentManagerClass) {
        TextureTarget->ClearColor = ASpProxyMeshComponentManager::GetReservedIdAsLinearColor(); // never allocated as a proxy ID, so it can't be confused with rendered geometry
    } else {
        TextureTarget->ClearColor = FLinearColor(1.0f, 0.0f, 1.0f, 1.0f);                       // bright pink, so it is easy to distinguish from rendered pixels
    }

    if (bOverrideTextureRenderTargetFormat) {
        TextureTarget->RenderTargetFormat = TextureRenderTargetFormat;
    }

    // The sRGB flag is copied into the render target resource when it is created in InitAutoFormat(...) (see
    // FTextureRenderTarget2DResource::GetCreateFlags() in Engine/Source/Runtime/Engine/Private/TextureRenderTarget2D.cpp),
    // so we need to fully configure the render target before calling InitAutoFormat(...).
    if (bOverrideTextureRenderTargetSRGB) {
        TextureTarget->SRGB = bTextureRenderTargetSRGB;
    }

    if (bOverrideTextureRenderTargetForceLinearGamma) {
        TextureTarget->bForceLinearGamma = bTextureRenderTargetForceLinearGamma;
    }

    if (bOverrideTextureRenderTargetGamma) {
        TextureTarget->TargetGamma = TextureRenderTargetGamma;
    }

    TextureTarget->InitAutoFormat(Width, Height);

    if (showFlagsNeedHitProxyRendering()) {
        SP_ASSERT(TextureTarget->GetFormat() == PF_B8G8R8A8);
        SP_ASSERT(!TextureTarget->IsSRGB()); // otherwise the hit proxy IDs would be sRGB-encoded when they are copied into the render target,
                                             // see FTextureRenderTarget2DResource::GetCreateFlags() in Engine/Source/Runtime/Engine/Private/TextureRenderTarget2D.cpp
    }

    bool clear_render_target = true;
    TextureTarget->UpdateResourceImmediate(clear_render_target);

    // Save the user's state that we modify below, so Terminate() can restore it exactly.
    SavedWeightedBlendables = PostProcessSettings.WeightedBlendables;

    if (Material) {
        PostProcessSettings.AddBlendable(Material, 1.0f);

        // Our camera sensor blueprints read some GBuffer values (e.g., Metallic, Roughness) using UInt8, which is only
        // lossless if the GBuffer stores these values as 8-bit unorm values. This is the case for the default r.GBufferFormat=1,
        // but not for r.GBufferFormat=5, which stores these values as 16-bit floats (see FetchLegacyGBufferInfo(...) in
        // Engine/Source/Runtime/RenderCore/Private/GBufferInfo.cpp).
        if (ChannelDataType == ESpArrayDataType::UInt8) {
            IConsoleVariable* cvar = IConsoleManager::Get().FindConsoleVariable(Unreal::toTCharPtr("r.GBufferFormat"));
            SP_ASSERT(cvar);
            if (cvar->GetInt() != 1) {
                SP_LOG("WARNING: r.GBufferFormat is ", cvar->GetInt(), " (expected 1), so reading GBuffer values using UInt8 may lose precision.");
            }
        }
    }

    // Save the user's state that we modify below, so Terminate() can restore it exactly.
    SavedPrimitiveRenderMode = PrimitiveRenderMode;
    SavedShowOnlyActors      = ShowOnlyActors;
    SavedHiddenActors        = HiddenActors;

    if (ProxyMeshComponentManagerClass) {
        PrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList;
        ASpProxyMeshComponentManager* manager = UnrealUtils::findActorByClass<ASpProxyMeshComponentManager>(ProxyMeshComponentManagerClass, GetWorld()); // add exactly one manager to the show list
        ShowOnlyActors.Add(manager);
    } else {
        std::vector<ASpProxyMeshComponentManager*> managers = UnrealUtils::findActorsByType<ASpProxyMeshComponentManager>(GetWorld()); // a scene might have a non-visualizer and a visualizer manager, so hide both
        for (auto manager : managers) {
            HiddenActors.Add(manager);
        }
    }

    if (BufferingMode == ESpBufferingMode::DoubleBuffered || UserSceneTextureNames.Num() > 0 || showFlagsNeedSceneViewExtension()) {
        // Save the user's state that we modify below, so Terminate() can restore it exactly.
        bSavedAlwaysPersistRenderingState = bAlwaysPersistRenderingState;

        bAlwaysPersistRenderingState = true; // ensure that the underlying view-state data is stable across frames so FSpSceneViewExtensionBase can match view-state data to this component
        scene_view_extension_ = FSceneViewExtensions::NewExtension<FSpSceneViewExtension>();
        scene_view_extension_->initialize(this);
    }

    // allocate memory

    {
        SpArrayDataType channel_data_type = Unreal::getEnumValueAs<SpArrayDataType, ESpArrayDataType>(ChannelDataType);
        uint64_t num_bytes                = Height*Width*NumChannelsPerPixel*SpArrayDataTypeUtils::getSizeOf(channel_data_type);

        texture_readback_desc_.width_                  = Width;
        texture_readback_desc_.height_                 = Height;
        texture_readback_desc_.num_channels_per_pixel_ = NumChannelsPerPixel;
        texture_readback_desc_.channel_data_type_      = channel_data_type;

        if (bUseSharedMemory) {
            SP_ASSERT(!texture_readback_desc_.shared_memory_region_);
            texture_readback_desc_.shared_memory_region_ = std::make_unique<SharedMemoryRegion>(num_bytes);
            SP_ASSERT(texture_readback_desc_.shared_memory_region_);
            std::string shared_memory_name = "smem:sp_scene_capture_component_2d";
            texture_readback_desc_.shared_memory_view_ = SpArraySharedMemoryView(texture_readback_desc_.shared_memory_region_->getView(), shared_memory_name, SpArraySharedMemoryUsageFlags::ReturnValue);
            SpFuncComponent->registerSharedMemoryView(texture_readback_desc_.shared_memory_view_); // name needs to be unique per USpFuncComponent
        } else if (BufferingMode == ESpBufferingMode::DoubleBuffered || BufferingMode == ESpBufferingMode::TripleBuffered) {
            texture_readback_desc_.scratchpad_.resize(num_bytes);
        }
    }

    // allocate readback buffers

    if (BufferingMode == ESpBufferingMode::SingleBuffered || BufferingMode == ESpBufferingMode::DoubleBuffered) {
        texture_readback_desc_.rhi_gpu_texture_readbacks_ = {
            std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_A")), nullptr};
        SP_ASSERT(texture_readback_desc_.rhi_gpu_texture_readbacks_.at(0));
    } else if (BufferingMode == ESpBufferingMode::TripleBuffered) {
        texture_readback_desc_.rhi_gpu_texture_readbacks_ = {
            std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_A")),
            std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_B")) };
        SP_ASSERT(texture_readback_desc_.rhi_gpu_texture_readbacks_.at(0));
        SP_ASSERT(texture_readback_desc_.rhi_gpu_texture_readbacks_.at(1));
    }

    //
    // user scene textures
    //

    for (auto& name : UserSceneTextureNames) {

        std::string name_string = Unreal::toStdString(name);

        // construct the desc in place because TextureReadbackDesc is non-movable (it holds a std::atomic)
        auto [itr, inserted] = user_scene_texture_readback_descs_.try_emplace(name_string);
        SP_ASSERT(inserted);
        TextureReadbackDesc& texture_readback_desc = itr->second;

        SP_ASSERT(UserSceneTextureMaterialDescs.Contains(name));
        const FSpUserSceneTextureMaterialDesc& user_scene_texture_material_desc = UserSceneTextureMaterialDescs[name];

        // validate user_scene_texture_material_desc
        SP_ASSERT(user_scene_texture_material_desc.Material);
        SP_ASSERT(user_scene_texture_material_desc.ResolutionDivisorWidth >= 1 && user_scene_texture_material_desc.ResolutionDivisorHeight >= 1);

        PostProcessSettings.AddBlendable(user_scene_texture_material_desc.Material, 1.0f);

        // Allocate memory. The engine allocates each UserSceneTexture using the scene color format (see FMinimalSceneTextures::FindOrAddUserSceneTexture(...)
        // in Engine/Source/Runtime/Renderer/Private/SceneTextures.cpp), so it is not possible to choose a format per UserSceneTexture.
        // Moreover, the scene color format is always PF_FloatRGBA when a UserSceneTexture is written during a scene
        // capture, regardless of r.SceneColorFormat. This is because post-processing is disabled for all scene capture
        // sources except SCS_FinalColorLDR, SCS_FinalColorHDR, and SCS_FinalToneCurveHDR (see CaptureNeedsSceneColor(...)
        // in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp), and these sources require an alpha
        // channel (see SceneCaptureRequiresAlphaChannel(...) in Engine/Source/Runtime/Renderer/Private/SceneRendering.cpp),
        // which forces PF_FloatRGBA (see GetSceneColorFormat(...) in Engine/Source/Runtime/Engine/Private/SceneTexturesConfig.cpp).
        // So we can always use 4-channel Float16 here, and we assert that the format is PF_FloatRGBA in postRenderViewFamily_RenderThread(...).

        int height                        = FMath::DivideAndRoundUp(Height, user_scene_texture_material_desc.ResolutionDivisorHeight);
        int width                         = FMath::DivideAndRoundUp(Width, user_scene_texture_material_desc.ResolutionDivisorWidth);
        int num_channels_per_pixel        = 4;
        SpArrayDataType channel_data_type = SpArrayDataType::Float16;
        uint64_t num_bytes                = height*width*num_channels_per_pixel*SpArrayDataTypeUtils::getSizeOf(channel_data_type);

        texture_readback_desc.width_                  = width;
        texture_readback_desc.height_                 = height;
        texture_readback_desc.num_channels_per_pixel_ = num_channels_per_pixel;
        texture_readback_desc.channel_data_type_      = channel_data_type;

        if (bUseSharedMemory) {
            texture_readback_desc.shared_memory_region_ = std::make_unique<SharedMemoryRegion>(num_bytes);
            SP_ASSERT(texture_readback_desc.shared_memory_region_);
            std::string shared_memory_name = "smem:sp_scene_capture_component_2d:" + name_string;
            texture_readback_desc.shared_memory_view_ = SpArraySharedMemoryView(texture_readback_desc.shared_memory_region_->getView(), shared_memory_name, SpArraySharedMemoryUsageFlags::ReturnValue);
            SpFuncComponent->registerSharedMemoryView(texture_readback_desc.shared_memory_view_); // name needs to be unique per USpFuncComponent
        } else if (BufferingMode == ESpBufferingMode::DoubleBuffered || BufferingMode == ESpBufferingMode::TripleBuffered) {
            texture_readback_desc.scratchpad_.resize(num_bytes);
        }

        // allocate readback buffers

        if (BufferingMode == ESpBufferingMode::SingleBuffered || BufferingMode == ESpBufferingMode::DoubleBuffered) {
            texture_readback_desc.rhi_gpu_texture_readbacks_ = {
                std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_A_" + name_string)), nullptr};
            SP_ASSERT(texture_readback_desc.rhi_gpu_texture_readbacks_.at(0));
        } else if (BufferingMode == ESpBufferingMode::TripleBuffered) {
            texture_readback_desc.rhi_gpu_texture_readbacks_ = {
                std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_A_" + name_string)),
                std::make_unique<FRHIGPUTextureReadback>(Unreal::createFName("rhi_gpu_texture_readback_B_" + name_string)) };
            SP_ASSERT(texture_readback_desc.rhi_gpu_texture_readbacks_.at(0));
            SP_ASSERT(texture_readback_desc.rhi_gpu_texture_readbacks_.at(1));
        }
    }

    // initialize state for capturing explicitly at the end of each world tick

    if (bCaptureEveryFrame) {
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

    // By default (r.HairStrands.WriteGBufferData=1), hair strands only write a dummy normal and shading model into the
    // GBuffer, so our post-process materials would read a constant WorldNormal and no other GBuffer data for hair
    // pixels. The editor's buffer visualization modes write the entire GBuffer instead (see RenderHairComposition(...)
    // in Engine/Source/Runtime/Renderer/Private/HairStrands/HairStrandsComposition.cpp). So we set r.HairStrands.WriteGBufferData=3
    // to write the entire GBuffer while any component is initialized, and restore the previous value when the last
    // component is terminated. The renderer reads this variable directly on the render thread, but it doesn't have the
    // ECVF_RenderThreadSafe flag, so setting it on the game thread takes effect immediately.
    if (hair_strands_write_gbuffer_data_ref_count == 0) {
        IConsoleVariable* cvar = IConsoleManager::Get().FindConsoleVariable(Unreal::toTCharPtr("r.HairStrands.WriteGBufferData"));
        SP_ASSERT(cvar);
        hair_strands_write_gbuffer_data_saved_value = cvar->GetInt();
        cvar->SetWithCurrentPriority(3);
    }
    hair_strands_write_gbuffer_data_ref_count++;

    // initialize state for measuring "standalone" and "standalone + extra work" frame rates

    if (bPrintFrameTimeEveryFrame || bReadPixelsEveryFrame) {
        begin_frame_handle_ = FCoreDelegates::OnBeginFrame.AddUObject(this, &USpSceneCaptureComponent2D::beginFrameHandler);
    }

    if (bReadPixelsEveryFrame) {
        end_frame_handle_ = FCoreDelegates::OnEndFrame.AddUObject(this, &USpSceneCaptureComponent2D::endFrameHandler);
    }

    if (bPrintFrameTimeEveryFrame) {
        int num_samples = 100;
        previous_time_deltas_.set_capacity(num_samples);
    }

    // register SpFuncs

    SpFuncComponent->registerFunc("enqueue_read_pixels", [this](SpFuncDataBundle& args) -> SpFuncDataBundle {
        SP_ASSERT(!bReadPixelsEveryFrame);

        if (BufferingMode == ESpBufferingMode::DoubleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs();
            enqueueReadPixelsDoubleBuffered(texture_readback_minimal_descs);
        } else if (BufferingMode == ESpBufferingMode::TripleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs(); // in triple-buffered case, must be called exactly once per enqueue
            enqueueReadPixelsTripleBuffered(texture_readback_minimal_descs);
        } else {
            SP_ASSERT(false);
        }

        return SpFuncDataBundle();
    });

    SpFuncComponent->registerFunc("read_pixels", [this](SpFuncDataBundle& args) -> SpFuncDataBundle {
        if (BufferingMode == ESpBufferingMode::SingleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs();
            return readPixelsSingleBuffered(texture_readback_minimal_descs);
        } else if (BufferingMode == ESpBufferingMode::DoubleBuffered) {
            return readPixelsDoubleBuffered();
        } else if (BufferingMode == ESpBufferingMode::TripleBuffered) {
            return readPixelsTripleBuffered();
        } else {
            SP_ASSERT(false);
            return SpFuncDataBundle();
        }
    });

    request_path_tracer_reset_          = false;
    request_override_is_offline_render_ = false;
    request_is_offline_render_          = false;

    initialized_   = true;
    bIsInitialized = true;

    SetVisibility(true); // enable rendering to texture
}

void USpSceneCaptureComponent2D::Terminate()
{
    if (!IsInitialized()) {
        return;
    }

    // The render thread can still be accessing our state if we registered a scene view extension (whose render-thread
    // callbacks access this component), or if we enqueued asynchronous readback commands (which hold raw pointers
    // into our readback descs). So in these cases, we need to flush before we terminate the scene view extension and
    // destroy our readback descs. Single-buffered mode doesn't need a flush because it flushes after every readback.

    if (BufferingMode == ESpBufferingMode::DoubleBuffered || BufferingMode == ESpBufferingMode::TripleBuffered || UserSceneTextureNames.Num() > 0 || showFlagsNeedSceneViewExtension()) {
        FlushRenderingCommands();
    }

    SetVisibility(false); // disable rendering to texture, doesn't queue any work on the render thread so safe to call after FlushRenderingCommands()

    initialized_   = false;
    bIsInitialized = false;

    request_path_tracer_reset_          = false;
    request_override_is_offline_render_ = false;
    request_is_offline_render_          = false;

    // unregister SpFuncs
    SpFuncComponent->unregisterFunc("enqueue_read_pixels");
    SpFuncComponent->unregisterFunc("read_pixels");

    // terminate state for measuring "standalone" and "standalone + extra work" frame rates
    if (bPrintFrameTimeEveryFrame || bReadPixelsEveryFrame) {
        FCoreDelegates::OnBeginFrame.Remove(begin_frame_handle_);
        begin_frame_handle_.Reset();
    }
    if (bReadPixelsEveryFrame) {
        FCoreDelegates::OnEndFrame.Remove(end_frame_handle_);
        end_frame_handle_.Reset();
    }

    // restore r.HairStrands.WriteGBufferData
    SP_ASSERT(hair_strands_write_gbuffer_data_ref_count > 0);
    hair_strands_write_gbuffer_data_ref_count--;
    if (hair_strands_write_gbuffer_data_ref_count == 0) {
        IConsoleVariable* cvar = IConsoleManager::Get().FindConsoleVariable(Unreal::toTCharPtr("r.HairStrands.WriteGBufferData"));
        SP_ASSERT(cvar);
        cvar->SetWithCurrentPriority(hair_strands_write_gbuffer_data_saved_value);
    }

    // terminate state for capturing explicitly at the end of each world tick
    if (bCaptureEveryFrame) {
        FSlateThrottleManager::Get().DisableThrottle(false);
        FWorldDelegates::OnWorldTickEnd.Remove(world_tick_end_handle_);
        world_tick_end_handle_.Reset();
    }

    //
    // user scene textures
    //

    if (UserSceneTextureNames.Num() > 0) {
        for (auto& name : UserSceneTextureNames) {
            SP_ASSERT(UserSceneTextureMaterialDescs.Contains(name));

            if (bUseSharedMemory) {
                std::string name_string = Unreal::toStdString(name);
                SP_ASSERT(user_scene_texture_readback_descs_.contains(name_string));

                TextureReadbackDesc& texture_readback_desc = user_scene_texture_readback_descs_.at(name_string);
                SP_ASSERT(texture_readback_desc.shared_memory_region_);

                SpFuncComponent->unregisterSharedMemoryView(texture_readback_desc.shared_memory_view_);
            }
        }

        user_scene_texture_readback_descs_.clear();
    }

    // de-allocate memory
    if (bUseSharedMemory) {
        SP_ASSERT(texture_readback_desc_.shared_memory_region_);
        SpFuncComponent->unregisterSharedMemoryView(texture_readback_desc_.shared_memory_view_);
    }

    // reset in-place because texture_readback_desc_ is non-movable and non-copyable
    std::destroy_at(&texture_readback_desc_);
    std::construct_at(&texture_readback_desc_);

    if (BufferingMode == ESpBufferingMode::DoubleBuffered || UserSceneTextureNames.Num() > 0 || showFlagsNeedSceneViewExtension()) {
        SP_ASSERT(scene_view_extension_);
        scene_view_extension_->terminate();
        scene_view_extension_ = nullptr;
        bAlwaysPersistRenderingState = bSavedAlwaysPersistRenderingState;
        bSavedAlwaysPersistRenderingState = false;
    }

    // restore the user's state that we modified in Initialize()

    HiddenActors        = SavedHiddenActors;
    ShowOnlyActors      = SavedShowOnlyActors;
    PrimitiveRenderMode = SavedPrimitiveRenderMode;

    SavedHiddenActors.Empty();
    SavedShowOnlyActors.Empty();

    SavedPrimitiveRenderMode = ESceneCapturePrimitiveRenderMode::PRM_LegacySceneCapture;

    // this also removes the blendables we added in Initialize()
    PostProcessSettings.WeightedBlendables = SavedWeightedBlendables;
    SavedWeightedBlendables.Array.Empty();

    TextureTarget      = SavedTextureTarget;
    SavedTextureTarget = nullptr;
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
    request_path_tracer_reset_ = true;
}

void USpSceneCaptureComponent2D::RequestSetOfflineRender(bool bOverrideIsOfflineRender, bool bIsOfflineRender)
{
    SP_ASSERT(IsInitialized());
    request_override_is_offline_render_ = bOverrideIsOfflineRender;
    request_is_offline_render_          = bIsOfflineRender;
}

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
            view.RoughnessOverrideParameter = FVector2D(0.0, 0.0);
        }

        if (show_flag_name == "Diffuse" && !engine_show_flag_setting.Enabled) {
            view.DiffuseOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
        }

        if (show_flag_name == "Specular" && !engine_show_flag_setting.Enabled) {
            view.SpecularOverrideParameter = FVector4f(0.0f, 0.0f, 0.0f, 0.0f);
        }
    }

    if (request_path_tracer_reset_) {
        view.bForcePathTracerReset = true;
        request_path_tracer_reset_ = false;
    }

    if (request_override_is_offline_render_) {
        view.bIsOfflineRender = request_is_offline_render_;
    }
}

void USpSceneCaptureComponent2D::postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family)
{
    // Copy each active UserSceneTexture's transient render-graph texture into our persistent pooled render target
    // so it can be read back to the CPU later. The view family is a FViewFamilyInfo (a renderer-private type), whose
    // GetSceneTextures() gives us the UserSceneTextures map. That map is keyed by the material's internal output
    // name (FSpUserSceneTextureMaterialDesc::InternalName), whereas our readback desc map is keyed by public name.

    if (UserSceneTextureNames.Num() > 0) {
        SP_ASSERT(view_family.bIsViewFamilyInfo); // guard the static_cast below
        const FSceneTextures& scene_textures = static_cast<FViewFamilyInfo&>(view_family).GetSceneTextures();

        for (auto& name : UserSceneTextureNames) {
            SP_ASSERT(UserSceneTextureMaterialDescs.Contains(name));
            const FSpUserSceneTextureMaterialDesc& user_scene_texture_material_desc = UserSceneTextureMaterialDescs[name];

            std::string name_string = Unreal::toStdString(name);
            SP_ASSERT(user_scene_texture_readback_descs_.contains(name_string));
            TextureReadbackDesc& texture_readback_desc = user_scene_texture_readback_descs_.at(name_string);

            FName internal_name_fname = Unreal::getFName(user_scene_texture_material_desc.InternalName);
            SP_ASSERT(scene_textures.UserSceneTextures.Contains(internal_name_fname));
            const TArray<FTransientUserSceneTexture>& transient_user_scene_textures = scene_textures.UserSceneTextures[internal_name_fname];
            const FTransientUserSceneTexture& transient_user_scene_texture          = transient_user_scene_textures[0]; // the engine swaps the most recently written resolution to index 0 in FindOrAddUserSceneTexture()

            // Verify the configured resolution divisor matches the actual transient resource, and that the transient
            // extent is at least the divisor-derived dims we sized our buffers for. The transient can be larger: the
            // engine quantizes the scene-texture extent up to a multiple of 4 (8 under Substrate, possibly more via a
            // suggested divisor) in QuantizeSceneBufferSize(), so the transient is DivideAndRoundUp(quantized extent,
            // ResolutionDivisor). That padding is on the right/bottom; the view still renders into the top-left rect,
            // so copyPixelsFromStagingToCPU_RenderThread() reads back exactly our top-left (width, height) sub-region
            // using the staging row pitch. Checked here every frame, so all buffering modes rely on it.

            SP_ASSERT(transient_user_scene_texture.ResolutionDivisor.X == user_scene_texture_material_desc.ResolutionDivisorWidth);
            SP_ASSERT(transient_user_scene_texture.ResolutionDivisor.Y == user_scene_texture_material_desc.ResolutionDivisorHeight);
            SP_ASSERT(transient_user_scene_texture.Texture->Desc.Extent.X >= FMath::DivideAndRoundUp(Width, user_scene_texture_material_desc.ResolutionDivisorWidth));
            SP_ASSERT(transient_user_scene_texture.Texture->Desc.Extent.Y >= FMath::DivideAndRoundUp(Height, user_scene_texture_material_desc.ResolutionDivisorHeight));
            SP_ASSERT(transient_user_scene_texture.Texture->Desc.Format == PF_FloatRGBA);

            // Extract the transient texture into the desc's persistent pooled render target, leaving it in SRVMask
            // so copyPixelsFromStagingToCPU_RenderThread()'s SRVMask->CopySrc transition is valid on readback. The
            // key already exists (populated in Initialize()) and std::map node addresses are stable, so the address
            // we hand to QueueTextureExtraction() stays valid until graph execution.

            TRefCountPtr<IPooledRenderTarget>* pooled_render_target_ptr = &(texture_readback_desc.pooled_render_target_);
            graph_builder.QueueTextureExtraction(transient_user_scene_texture.Texture, pooled_render_target_ptr, ERHIAccess::SRVMask);
        }
    }

    // Double-buffered staging-to-CPU copy step happens here. Copy each pending staging readback to the CPU and 
    // decrement its pending counter. Triple-buffered staging-to-CPU completes inside its own enqueue command
    // instead.

    if (BufferingMode == ESpBufferingMode::DoubleBuffered) {
        if (bReadPixelData) {

            // Gate the staging-to-CPU consume on num_staging_copies_pending_ (bumped on the render thread once the matching
            // EnqueueCopy() executed), not num_readbacks_pending_ (bumped on the game thread at enqueue time), so we never
            // Lock() a staging texture that hasn't been populated yet. num_staging_copies_pending_ <= num_readbacks_pending_
            // always, so when we consume we decrement both: num_staging_copies_pending_ closes the gate, and
            // num_readbacks_pending_ releases readPixelsImpl()'s game-thread wait.

            SP_ASSERT(texture_readback_desc_.num_staging_copies_pending_ >= 0);
            if (texture_readback_desc_.num_staging_copies_pending_ > 0) {
                void* dest_ptr = nullptr;
                if (bUseSharedMemory) {
                    dest_ptr = texture_readback_desc_.shared_memory_view_.data_;
                } else {
                    dest_ptr = texture_readback_desc_.scratchpad_.data();
                }

                FRHIGPUTextureReadback* readback = texture_readback_desc_.rhi_gpu_texture_readbacks_.at(0).get(); // always use index 0 for DoubleBuffered
                SP_ASSERT(readback);

                copyPixelsFromStagingToCPU_RenderThread(readback, dest_ptr, texture_readback_desc_);
                texture_readback_desc_.num_staging_copies_pending_--;
                texture_readback_desc_.num_readbacks_pending_--;
                SP_ASSERT(texture_readback_desc_.num_staging_copies_pending_ >= 0);
                SP_ASSERT(texture_readback_desc_.num_readbacks_pending_ >= 0);
            }

            for (auto& name : UserSceneTextureNames) {
                std::string name_string = Unreal::toStdString(name);
                SP_ASSERT(user_scene_texture_readback_descs_.contains(name_string));
                TextureReadbackDesc& texture_readback_desc = user_scene_texture_readback_descs_.at(name_string);

                SP_ASSERT(texture_readback_desc.num_staging_copies_pending_ >= 0);
                if (texture_readback_desc.num_staging_copies_pending_ > 0) {
                    void* dest_ptr = nullptr;
                    if (bUseSharedMemory) {
                        dest_ptr = texture_readback_desc.shared_memory_view_.data_;
                    } else {
                        dest_ptr = texture_readback_desc.scratchpad_.data();
                    }

                    FRHIGPUTextureReadback* readback = texture_readback_desc.rhi_gpu_texture_readbacks_.at(0).get(); // always use index 0 for DoubleBuffered
                    SP_ASSERT(readback);

                    copyPixelsFromStagingToCPU_RenderThread(readback, dest_ptr, texture_readback_desc);
                    texture_readback_desc.num_staging_copies_pending_--;
                    texture_readback_desc.num_readbacks_pending_--;
                    SP_ASSERT(texture_readback_desc.num_staging_copies_pending_ >= 0);
                    SP_ASSERT(texture_readback_desc.num_readbacks_pending_ >= 0);
                }
            }
        }
    }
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

//
// callbacks
//

void USpSceneCaptureComponent2D::worldTickEndHandler(UWorld* world, ELevelTick level_tick, float delta_seconds)
{
    // When bCaptureEveryFrame is true, USceneCaptureComponent2D::TickComponent(...) adds this component to the engine's
    // deferred capture queue, which is rendered when a viewport for this world begins rendering its view family (see
    // SceneCaptureUpdateDeferredCapturesInternal(...) in Engine/Source/Runtime/Engine/Private/Components/SceneCaptureComponent.cpp).
    // But we can't rely on this behavior. If a game viewport has bDisableWorldRendering set, then it never begins
    // rendering its view family. And editor viewports skip rendering in various situations (e.g., when realtime is
    // disabled, when Slate is throttling, or when the viewport isn't visible; see UEditorEngine::UpdateSingleViewportClient(...)
    // in Engine/Source/Editor/UnrealEd/Private/EditorEngine.cpp). In these cases, the deferred capture would not be
    // rendered. So we skip USceneCaptureComponent2D::TickComponent(...) (see TickComponent(...) above), and we always
    // render the capture explicitly here instead, so the capture is rendered exactly once per world tick. We don't
    // call USceneCaptureComponent::UpdateDeferredCaptures(...) here because it would render and remove every capture
    // in the queue for this world, which could interfere with capture components that aren't managed by SPEAR.

    // We render the capture after the world has finished ticking (i.e., after the game thread state for this frame
    // is final), and before any OnEndFrame handlers execute (i.e., before any readback for this frame is enqueued),
    // which matches when the deferred capture would be rendered. We use OnWorldTickEnd rather than OnWorldPostActorTick
    // because the latter isn't broadcast when the game is paused, but our TickComponent(...) still executes when the
    // game is paused (see bTickEvenWhenPaused above). We don't call CaptureScene() because it emits a warning when
    // bCaptureEveryFrame is true, so we replicate its implementation here. Note that we don't set
    // bSuppressGpuCaptureOrDump = false like CaptureScene() does, because this isn't an explicit capture request.

    SP_ASSERT(bCaptureEveryFrame);

    if (world != GetWorld()) {
        return;
    }

    if (world->Scene && IsVisible() && !IsCulledByDetailMode()) {
        world->SendAllEndOfFrameUpdates();
        UpdateSceneCaptureContents(world->Scene);
    }
}

void USpSceneCaptureComponent2D::beginFrameHandler()
{
    if (bPrintFrameTimeEveryFrame) {
        updateFrameTime();
    }

    if (bReadPixelsEveryFrame) {

        // single-buffered does all its work in endFrameHandler(), so there is nothing to enqueue here
        if (BufferingMode == ESpBufferingMode::SingleBuffered) {
            return;
        }

        if (BufferingMode == ESpBufferingMode::DoubleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs();
            enqueueReadPixelsDoubleBuffered(texture_readback_minimal_descs);
        } else if (BufferingMode == ESpBufferingMode::TripleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs(); // in triple-buffered case, must be called exactly once per enqueue
            enqueueReadPixelsTripleBuffered(texture_readback_minimal_descs);
        } else {
            SP_ASSERT(false);
        }
    }
}

void USpSceneCaptureComponent2D::endFrameHandler()
{
    if (bReadPixelsEveryFrame) {
        if (BufferingMode == ESpBufferingMode::SingleBuffered) {
            std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs = requestUpdateAndGetTextureReadbackMinimalDescs();
            scratchpad_data_bundle_ = readPixelsSingleBuffered(texture_readback_minimal_descs);
        } else if (BufferingMode == ESpBufferingMode::DoubleBuffered) {
            scratchpad_data_bundle_ = readPixelsDoubleBuffered();
        } else if (BufferingMode == ESpBufferingMode::TripleBuffered) {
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
    SP_ASSERT(BufferingMode == ESpBufferingMode::SingleBuffered);
    SP_ASSERT(IsInitialized());

    SpFuncDataBundle return_values;

    // Build every packed array and resolve its CPU destination pointer into the corresponding minimal desc, then move
    // the whole map into the batched command below.

    for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
        SpPackedArray packed_array = getPackedArray(texture_readback_minimal_desc);
        if (bReadPixelData) {
            texture_readback_minimal_desc.dest_ptr_ = packed_array.view_;
            SP_ASSERT(texture_readback_minimal_desc.dest_ptr_);
        }
        Std::insert(return_values.packed_arrays_, name, std::move(packed_array));
    }

    if (bReadPixelData) {

        // Enqueue every GPU-to-staging copy first, then flush once, then copy every staging buffer to the CPU. The
        // whole batch lives in a single ENQUEUE_RENDER_COMMAND because copyPixelsFromStagingToCPU_RenderThread()
        // blocks on each readback's Lock(), so we can't interleave a Lock() before the one flush that dispatches all
        // the copies. Everything is synchronous (we FlushRenderingCommands() below), so the borrowed readback and
        // src_texture pointers stay valid for the duration of the command, as do the dest_ptrs (which point into the
        // packed arrays we already moved into return_values, whose backing buffers are stable across the move).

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
    SP_ASSERT(BufferingMode == ESpBufferingMode::DoubleBuffered);
    SP_ASSERT(IsInitialized());

    if (bReadPixelData) {

        // Increment the pending counter for every texture (decremented later on the render thread in
        // postRenderViewFamily_RenderThread(), waited on in readPixelsImpl()). num_readbacks_pending_ points at the
        // persistent desc's counter, since the minimal descs are transient.

        for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
            SP_ASSERT(texture_readback_minimal_desc.num_readbacks_pending_ptr_);
            SP_ASSERT(*texture_readback_minimal_desc.num_readbacks_pending_ptr_ >= 0);
            (*texture_readback_minimal_desc.num_readbacks_pending_ptr_)++;
        }

        // Enqueue every GPU-to-staging copy in a single command, then do a single flush. This command is async, so each
        // source texture must stay valid until it runs. For the main texture, TextureTarget keeps its source alive for
        // its lifetime. For a user scene texture, the minimal desc holds a pointer to the persistent desc's
        // pooled_render_target_, which enqueueCopyPixelsFromGPUToStaging_RenderThread() copies into a local reference
        // to keep the source alive through EnqueueCopy(). The staging-to-CPU copy and the matching pending-counter
        // decrement happen later in postRenderViewFamily_RenderThread().

        ENQUEUE_RENDER_COMMAND(SpEnqueueReadPixelsDoubleBuffered)(
            [this, texture_readback_minimal_descs = std::move(texture_readback_minimal_descs)](FRHICommandListImmediate& command_list) {
                for (auto& [name, texture_readback_minimal_desc] : texture_readback_minimal_descs) {
                    enqueueCopyPixelsFromGPUToStaging_RenderThread(command_list, texture_readback_minimal_desc);

                    // The staging texture is now populated, so the staging-to-CPU consume in postRenderViewFamily_RenderThread()
                    // is safe. Bump the render-thread consume gate here (not on the game thread) so a postRenderViewFamily
                    // callback that fires before this command executes cannot Lock() an empty slot (see num_staging_copies_pending_).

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
    SP_ASSERT(BufferingMode == ESpBufferingMode::DoubleBuffered);
    SP_ASSERT(IsInitialized());

    // Wait for and read back the CPU-side data for the main texture and every user scene texture. The staging-to-CPU
    // copy already happened on the render thread (in postRenderViewFamily_RenderThread()), so we just read the
    // persistent descs' buffers here; readPixelsImpl() spin-waits on each pending counter first. The main texture is
    // omitted entirely when bReadPrimaryPixelData is disabled, matching the descs assembled in
    // requestUpdateAndGetTextureReadbackMinimalDescs().

    SpFuncDataBundle return_values;
    if (bReadPrimaryPixelData) {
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
    SP_ASSERT(BufferingMode == ESpBufferingMode::TripleBuffered);
    SP_ASSERT(IsInitialized());

    if (bReadPixelData) {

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
        // its lifetime. For a user scene texture, the minimal desc holds a pointer to the persistent desc's
        // pooled_render_target_, which enqueueCopyPixelsFromGPUToStaging_RenderThread() copies into a local reference
        // to keep the source alive through EnqueueCopy().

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
    SP_ASSERT(BufferingMode == ESpBufferingMode::TripleBuffered);
    SP_ASSERT(IsInitialized());

    // Wait for and read back the CPU-side data for the main texture and every user scene texture. The staging-to-CPU
    // copy already happened on the render thread (inside the enqueue command, see enqueueReadPixelsTripleBuffered()),
    // so we just read the persistent descs' buffers here; readPixelsImpl() spin-waits on each pending counter first.
    // The main texture is omitted entirely when bReadPrimaryPixelData is disabled, matching the descs assembled in
    // requestUpdateAndGetTextureReadbackMinimalDescs().

    SpFuncDataBundle return_values;
    if (bReadPrimaryPixelData) {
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
    // triple-buffered that advances the per-desc ring-buffer state (readback_enqueue_index_/readback_primed_), so this
    // function must be called exactly once per enqueue.

    // We record only a stable source handle for each desc (the render target resource for the main texture; the
    // address of pooled_render_target_ for a user scene texture) and never resolve the live source texture here. The
    // render thread resolves it (see enqueueCopyPixelsFromGPUToStaging_RenderThread). This is what lets us avoid an
    // unsynchronized game-thread read of pooled_render_target_, which the render thread reassigns every frame.

    std::map<std::string, TextureReadbackMinimalDesc> texture_readback_minimal_descs;

    // main texture: record the stable resource pointer (its GetRenderTargetTexture() is resolved later on the render thread).
    if (bReadPrimaryPixelData) {
        FTextureRenderTargetResource* render_target_resource_ptr = TextureTarget->GameThread_GetRenderTargetResource();
        SP_ASSERT(render_target_resource_ptr);
        auto [current_readback, prev_readback] = requestSwapRHIGPUTextureReadbacks(texture_readback_desc_);
        TextureReadbackMinimalDesc texture_readback_minimal_desc = getTextureReadbackMinimalDesc(texture_readback_desc_, current_readback, prev_readback, render_target_resource_ptr, nullptr);
        Std::insert(texture_readback_minimal_descs, "data", std::move(texture_readback_minimal_desc));
    }

    // user scene textures: record the address of pooled_render_target_ (its GetRHI() is resolved later on the render thread)
    for (auto& name : UserSceneTextureNames) {
        std::string name_string = Unreal::toStdString(name);
        SP_ASSERT(user_scene_texture_readback_descs_.contains(name_string));
        TextureReadbackDesc& texture_readback_desc = user_scene_texture_readback_descs_.at(name_string);

        TRefCountPtr<IPooledRenderTarget>* pooled_render_target_ptr = &(texture_readback_desc.pooled_render_target_);
        auto [current_readback, prev_readback] = requestSwapRHIGPUTextureReadbacks(texture_readback_desc);
        TextureReadbackMinimalDesc texture_readback_minimal_desc = getTextureReadbackMinimalDesc(texture_readback_desc, current_readback, prev_readback, nullptr, pooled_render_target_ptr);
        Std::insert(texture_readback_minimal_descs, name_string, std::move(texture_readback_minimal_desc));
    }

    return texture_readback_minimal_descs;
}

std::pair<FRHIGPUTextureReadback*, FRHIGPUTextureReadback*> USpSceneCaptureComponent2D::requestSwapRHIGPUTextureReadbacks(TextureReadbackDesc& texture_readback_desc)
{
    // Resolve this frame's {current, prev} readback pointers according to the buffering mode. current_readback_ is the
    // GPU-to-staging target; prev_readback_ is the in-command staging-to-CPU source, or null if there is no in-command
    // copy this frame. For triple-buffered this advances the per-desc ring-buffer state, so it must be called exactly
    // once per enqueue.

    if (BufferingMode == ESpBufferingMode::SingleBuffered) {
        FRHIGPUTextureReadback* readback = texture_readback_desc.rhi_gpu_texture_readbacks_.at(0).get();
        return {readback, readback}; // single-buffered enqueues into and copies from the same readback
    } else if (BufferingMode == ESpBufferingMode::DoubleBuffered) {
        return {texture_readback_desc.rhi_gpu_texture_readbacks_.at(0).get(), nullptr}; // double-buffered has no in-command copy (it copies later in postRenderViewFamily_RenderThread)
    } else {
        SP_ASSERT(BufferingMode == ESpBufferingMode::TripleBuffered);
        int current_index = texture_readback_desc.readback_enqueue_index_;
        int prev_index = (current_index + 1) % 2;
        FRHIGPUTextureReadback* current_readback = texture_readback_desc.rhi_gpu_texture_readbacks_.at(current_index).get();
        FRHIGPUTextureReadback* prev_readback = nullptr;
        if (texture_readback_desc.readback_primed_) {
            prev_readback = texture_readback_desc.rhi_gpu_texture_readbacks_.at(prev_index).get(); // copy from the readback we wrote last frame
        }
        texture_readback_desc.readback_enqueue_index_ = prev_index; // advance the ring buffer
        texture_readback_desc.readback_primed_ = true;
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
    // scene texture's pooled_render_target_. The render thread later resolves whichever one is set to a live FRHITexture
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
    texture_readback_minimal_desc.num_staging_copies_pending_ptr_ = &texture_readback_desc.num_staging_copies_pending_;
    texture_readback_minimal_desc.render_target_resource_ptr_     = render_target_resource_ptr;
    texture_readback_minimal_desc.pooled_render_target_ptr_       = pooled_render_target_ptr;

    // Destination for the in-command staging-to-CPU copy. Only triple-buffered resolves it here (to the persistent
    // shared-memory or scratchpad buffer that readPixelsImpl() later returns). Single-buffered mode resolves its own
    // destination (the returned packed array's buffer) in readPixelsSingleBuffered(), and double-buffered copies
    // later in postRenderViewFamily_RenderThread(), so it never uses dest_ptr_.

    if (BufferingMode == ESpBufferingMode::TripleBuffered) {
        if (bUseSharedMemory) {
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

    if (bUseSharedMemory) {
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

    if (bReadPixelData) {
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

    if (!bUseSharedMemory && bReadPixelData) {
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
    // render target resource for the main texture, or a pointer to the persistent desc's pooled_render_target_ for a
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
    // before we reach here. That ordering is enforced by the render-thread consume gate (num_staging_copies_pending_)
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
// hit proxy rendering
//

#if WITH_EDITOR // defined in an auto-generated header
    void USpSceneCaptureComponent2D::renderHitProxies(FSceneInterface* scene)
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
        // primitives are included according to the global "Allow Select Translucent" editor setting (see Initialize() above).

        SP_ASSERT(scene);
        SP_ASSERT(TextureTarget);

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
        // show flag immediately afterwards.

        ShowFlags.SetHitProxies(false);
        USceneCaptureComponent2D::UpdateSceneCaptureContents(scene);
        ShowFlags.SetHitProxies(true);

        UWorld* world = scene->GetWorld();
        SP_ASSERT(world);

        FTextureRenderTargetResource* texture_render_target_resource = TextureTarget->GameThread_GetRenderTargetResource();
        SP_ASSERT(texture_render_target_resource);

        FIntPoint capture_size = FIntPoint(TextureTarget->GetSurfaceWidth(), TextureTarget->GetSurfaceHeight());

        // view family

        FEngineShowFlags engine_show_flags = ShowFlags;
        engine_show_flags.DisableAdvancedFeatures();
        engine_show_flags.SetPostProcessing(false);
        engine_show_flags.SetPostProcessMaterial(false);
        engine_show_flags.SetScreenPercentage(false); // screen percentage scaling would mix IDs when downsampling
        engine_show_flags.SetHitProxies(true);

        FSceneViewFamilyContext view_family(FSceneViewFamily::ConstructionValues(texture_render_target_resource, scene, engine_show_flags).SetRealtimeUpdate(true));
        view_family.FrameNumber  = scene->GetFrameNumber();
        view_family.FrameCounter = GFrameCounter;

        // view matrices

        FTransform transform  = GetComponentToWorld();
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
        if (bUseCustomProjectionMatrix) {
            projection_matrix = CustomProjectionMatrix;
        } else if (ProjectionType == ECameraProjectionMode::Orthographic) {
            SP_ASSERT(static_cast<bool>(ERHIZBuffer::IsInverted));

            // mimic BuildOrthoMatrix(...) in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp, orthographic
            // tiling is not supported (see Initialize() above)
            float x_axis_multiplier = 1.0f;
            float y_axis_multiplier = capture_size.X/static_cast<float>(capture_size.Y);
            float ortho_width       = OrthoWidth/2.0f;
            float ortho_height      = OrthoWidth/2.0f*x_axis_multiplier/y_axis_multiplier;
            float near_plane        = 0.0f;
            float far_plane         = UE_FLOAT_HUGE_DISTANCE/4.0f;
            float z_scale           = 1.0f/(far_plane - near_plane);
            float z_offset          = -near_plane;
            projection_matrix       = FReversedZOrthoMatrix(ortho_width, ortho_height, z_scale, z_offset);
        } else {
            SP_ASSERT(static_cast<bool>(ERHIZBuffer::IsInverted));

            float unscaled_fov = FOVAngle*static_cast<float>(PI)/360.0f;
            float fov          = FMath::Atan((1.0f + Overscan)*FMath::Tan(unscaled_fov));

            float near_clipping_plane = GNearClippingPlane;
            if (bOverride_CustomNearClippingPlane) {
                near_clipping_plane = CustomNearClippingPlane;
            }

            float x_axis_multiplier = 1.0f;
            float y_axis_multiplier = capture_size.X/static_cast<float>(capture_size.Y);
            projection_matrix       = FReversedZPerspectiveMatrix(fov, fov, x_axis_multiplier, y_axis_multiplier, near_clipping_plane, near_clipping_plane);
        }

        // view

        FSceneViewInitOptions view_init_options;
        view_init_options.SetViewRectangle(FIntRect(0, 0, capture_size.X, capture_size.Y));
        view_init_options.ViewFamily                       = &view_family;
        view_init_options.ViewActor                        = GetViewOwner();
        view_init_options.ViewOrigin                       = view_location;
        view_init_options.ViewRotationMatrix               = view_rotation_matrix;
        view_init_options.ProjectionMatrix                 = projection_matrix;
        view_init_options.BackgroundColor                  = FLinearColor::Black;
        view_init_options.OverrideFarClippingPlaneDistance = MaxViewDistanceOverride;
        view_init_options.FOV                              = FOVAngle;
        view_init_options.DesiredFOV                       = FOVAngle;
        view_init_options.bIsSceneCapture                  = true;
        view_init_options.SceneViewStateInterface          = GetViewState(0);
        view_init_options.LODDistanceFactor                = FMath::Clamp(LODDistanceFactor, 0.01f, 100.0f);

        if (world->GetWorldSettings()) {
            view_init_options.WorldToMetersScale = world->GetWorldSettings()->WorldToMeters;
        }

        FSceneView* view = new FSceneView(view_init_options); // owned by view_family
        SP_ASSERT(view);

        // mimic GetShowOnlyAndHiddenComponents(...) in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp

        for (auto& component : HiddenComponents) {
            UPrimitiveComponent* primitive_component = component.Get(); // nullptr if the component was destroyed
            if (primitive_component) {
                view->HiddenPrimitives.Add(primitive_component->GetPrimitiveSceneId());
            }
        }

        for (auto actor : HiddenActors) {
            if (actor) {
                for (auto component : actor->GetComponents()) {
                    UPrimitiveComponent* primitive_component = Cast<UPrimitiveComponent>(component);
                    if (primitive_component) {
                        view->HiddenPrimitives.Add(primitive_component->GetPrimitiveSceneId());
                    }
                }
            }
        }

        if (PrimitiveRenderMode == ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList) {
            view->ShowOnlyPrimitives.Emplace();

            for (auto& component : ShowOnlyComponents) {
                UPrimitiveComponent* primitive_component = component.Get(); // nullptr if the component was destroyed
                if (primitive_component) {
                    view->ShowOnlyPrimitives->Add(primitive_component->GetPrimitiveSceneId());
                }
            }

            for (auto actor : ShowOnlyActors) {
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
