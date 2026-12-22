//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpSceneViewExtension.h"

#include <RenderGraphFwd.h>        // TRDGUniformBufferRef
#include <SceneTexturesConfig.h>   // FSceneTextureUniformParameters
#include <SceneView.h>             // FSceneView, FSceneViewFamily
#include <SceneViewExtension.h>    // FAutoRegister, FSceneViewExtensionBase, FSceneViewExtensionContext
#include <ShaderParameterMacros.h> // FRenderTargetBindingSlots

#include "SpCore/Assert.h"
#include "SpCore/Log.h"

class FRDGBuilder;
struct FPostProcessingInputs;

FSpSceneViewExtension::FSpSceneViewExtension(const FAutoRegister& auto_register) : FSceneViewExtensionBase(auto_register)
{
    SP_LOG_CURRENT_FUNCTION();
}

FSpSceneViewExtension::~FSpSceneViewExtension()
{
    SP_LOG_CURRENT_FUNCTION();
}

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
