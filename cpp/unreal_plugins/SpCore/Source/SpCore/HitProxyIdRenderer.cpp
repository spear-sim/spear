//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/HitProxyIdRenderer.h"

#include <Camera/CameraTypes.h>               // ECameraProjectionMode
#include <CanvasTypes.h>                      // FCanvas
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
#include <LegacyScreenPercentageDriver.h>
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
#include <RendererInterface.h>                // IRendererModule::BeginRenderingViewFamily
#include <RenderingThread.h>                  // ENQUEUE_RENDER_COMMAND
#include <RHICommandList.h>                   // ERHIAccess, FRHICommandListImmediate, FRHITransitionInfo
#include <SceneInterface.h>
#include <SceneRenderBuilderInterface.h>      // ISceneRenderBuilder
#include <SceneView.h>                        // FSceneView, FSceneViewFamily, FSceneViewFamilyContext, FSceneViewInitOptions
#include <ShowFlags.h>                        // FEngineShowFlags
#include <Templates/Casts.h>
#include <Templates/UniquePtr.h>              // TUniquePtr
#include <TextureResource.h>                  // FTextureRenderTargetResource

#include "SpCore/Assert.h"

#if WITH_EDITOR // defined in an auto-generated header
    void HitProxyIdRenderer::renderHitProxies(
        USceneCaptureComponent2D* scene_capture_component,
        FSceneInterface* scene)
    {
        // A regular scene capture can't render hit proxies, because it always calls FSceneRenderer::Render(...), even
        // when the HitProxies show flag is enabled (see UpdateSceneCaptureContentDeferred_RenderThread(...) in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp).
        // The engine only calls FSceneRenderer::RenderHitProxies(...) when a view family with the HitProxies show flag
        // enabled is rendered via FRendererModule::BeginRenderingViewFamily(...), e.g., when the editor viewport
        // renders its hit proxies (see RenderViewFamilies_RenderThread(...) in Engine/Source/Runtime/Renderer/Private/SceneRendering.cpp).
        // So we construct our own view family and render it that way.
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
        // but then still renders the grooms later in the frame, which relies on the skipped setup work (see RunHairStrandsInterpolation_Strands(...)
        // in Engine/Plugins/Runtime/HairStrands/Source/HairStrandsCore/Private/GroomManager.cpp). UpdateSceneCaptureContents(...)
        // copies the show flags before returning, so we can re-enable the HitProxies show flag immediately afterwards.
        // We call the base class implementation explicitly, because derived classes might override UpdateSceneCaptureContents(...)
        // to call this function. UpdateSceneCaptureContents(...) only adds the regular scene capture to a scene render
        // builder, and the builder doesn't render anything until Execute() is called. So we use our own builder and
        // call Execute() before our hit proxy pass, rather than adding the regular scene capture to the caller's builder,
        // which might not be executed until after our hit proxy pass.

        TUniquePtr<ISceneRenderBuilder> scene_render_builder = ISceneRenderBuilder::Create(scene);
        SP_ASSERT(scene_render_builder);
        scene_capture_component->ShowFlags.SetHitProxies(false);
        scene_capture_component->USceneCaptureComponent2D::UpdateSceneCaptureContents(scene, *scene_render_builder);
        scene_capture_component->ShowFlags.SetHitProxies(true);
        scene_render_builder->Execute();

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
