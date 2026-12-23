//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpSceneViewExtension.h"

#include <Components/SceneCaptureComponent.h>
#include <Containers/IndirectArray.h>
#include <HAL/Platform.h>          // int32, uint32
#include <RenderGraphFwd.h>        // TRDGUniformBufferRef
#include <SceneManagement.h>       // FSceneViewStateInterface
#include <SceneTexturesConfig.h>   // FSceneTextureUniformParameters
#include <SceneTypes.h>            // FSceneViewStateReference
#include <SceneView.h>             // FSceneView, FSceneViewFamily
#include <SceneViewExtension.h>    // FAutoRegister, FSceneViewExtensionBase, FSceneViewExtensionContext
#include <ShaderParameterMacros.h> // FRenderTargetBindingSlots

#include "SpCore/Assert.h"
#include "SpCore/Std.h"

class FRDGBuilder;
struct FPostProcessingInputs;

bool FSpSceneViewExtension::IsActiveThisFrame_Internal(const FSceneViewExtensionContext& context) const
{
    return isInitialized();
}

void FSpSceneViewExtension::SetupViewFamily(FSceneViewFamily& in_view_family)
{
    if (shouldHandleViewFamily(&in_view_family)) {
        setupViewFamily(in_view_family);
    }
}

void FSpSceneViewExtension::SetupView(FSceneViewFamily& in_view_family, FSceneView& in_view)
{
    if (isInitialized() && shouldHandleView(&in_view_family, &in_view)) {
        setupView(in_view_family, in_view);
    }
}

void FSpSceneViewExtension::BeginRenderViewFamily(FSceneViewFamily& in_view_family)
{
    if (shouldHandleViewFamily(&in_view_family)) {
        beginRenderViewFamily(in_view_family);
    }
}

void FSpSceneViewExtension::PostRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& in_view, const FRenderTargetBindingSlots& render_targets, TRDGUniformBufferRef<FSceneTextureUniformParameters> scene_textures)
{
    if (isInitialized() && shouldHandleView(in_view.Family, &in_view)) {
        postRenderBasePassDeferred_RenderThread(graph_builder, in_view, render_targets);
    }
}

void FSpSceneViewExtension::PrePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs)
{
    if (isInitialized() && shouldHandleView(view.Family, &view)) {
        prePostProcessPass_RenderThread(graph_builder, view, inputs);
    }
}

void FSpSceneViewExtension::PostRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& in_view_family)
{
    if (shouldHandleViewFamily(&in_view_family)) {
        postRenderViewFamily_RenderThread(graph_builder, in_view_family);
    }
}

bool FSpSceneViewExtension::shouldHandleViewFamily(const FSceneViewFamily* view_family) const
{
    SP_ASSERT(view_family);

    if (!isInitialized()) {
        return false;
    }

    for (int i = 0; i < view_family->Views.Num(); i++) {
        const FSceneView* view = view_family->Views[i];
        if (shouldHandleView(view_family, view)) {
            return true;
        }
    }
    return false;
}

//
// FSpCaptureViewExtension
//

void FSpCaptureViewExtension::initialize(USceneCaptureComponent* scene_capture_component)
{
    SP_ASSERT(scene_capture_component);
    scene_capture_component_ = scene_capture_component;
    FSpSceneViewExtension::initialize();
}

void FSpCaptureViewExtension::terminate()
{
    FSpSceneViewExtension::terminate();
    scene_capture_component_ = nullptr;
}

bool FSpCaptureViewExtension::shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const
{
    SP_ASSERT(view_family);
    SP_ASSERT(view);
    SP_ASSERT(scene_capture_component_);

    FSceneViewStateInterface* view_state = view->State;
    if (!view_state) {
        return false;
    }

    uint32 view_state_key = view_state->GetViewKey();

    // We access the protected USceneCaptureComponent::ViewStates member directly instead of calling the public
    // USceneCaptureComponent::GetViewState(...) function, because GetViewState(...) can add, allocate, or destroy view
    // states, and we don't want to modify the component when checking if it owns a view.
    TIndirectArray<FSceneViewStateReference>& component_view_states = SP_PROTECTED_MEMBER_VARIABLE(USceneCaptureComponent, ViewStates)(scene_capture_component_);
    for (int32 i = 0; i < component_view_states.Num(); i++) {
        FSceneViewStateInterface* component_view_state = component_view_states[i].GetReference();
        if (component_view_state) {
            uint32 component_view_state_key = component_view_state->GetViewKey();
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

//
// FSpViewportViewExtension
//

void FSpViewportViewExtension::initialize(FSceneInterface* scene)
{
    SP_ASSERT(scene);
    scene_ = scene;
    FSpSceneViewExtension::initialize();
}

void FSpViewportViewExtension::terminate()
{
    FSpSceneViewExtension::terminate();
    scene_ = nullptr;
}

bool FSpViewportViewExtension::shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const
{
    SP_ASSERT(view_family);
    SP_ASSERT(view);
    SP_ASSERT(scene_);

    return view_family->Scene == scene_ && !view->bIsSceneCapture && !view->bIsReflectionCapture && !view->bIsPlanarReflection;
}
