//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <RenderGraphFwd.h>        // TRDGUniformBufferRef
#include <SceneTexturesConfig.h>   // FSceneTextureUniformParameters
#include <SceneView.h>             // FSceneView, FSceneViewFamily
#include <SceneViewExtension.h>    // FAutoRegister, FSceneViewExtensionBase, FSceneViewExtensionContext
#include <ShaderParameterMacros.h> // FRenderTargetBindingSlots

class FRDGBuilder;
struct FPostProcessingInputs;

//
// FSpSceneViewExtension forwards the FSceneViewExtensionBase callbacks that we need to derived classes, but only for
// the views that derived classes choose to handle, see shouldHandleView(...). For example,
// FSpSceneCaptureComponent2DViewExtension (see SpSceneCaptureComponent2D.h) handles the views of a single
// USpSceneCaptureComponent2D, and FSpProxyIdsVisualizerViewExtension (see SpProxyMeshComponentManager.h) handles
// the viewport views of a single world.
//

class FSpSceneViewExtension : public FSceneViewExtensionBase
{
public:
    FSpSceneViewExtension(const FAutoRegister& auto_register);
    ~FSpSceneViewExtension() override;

    // FSceneViewExtensionBase interface
    bool IsActiveThisFrame_Internal(const FSceneViewExtensionContext& context) const override;
    void SetupViewFamily(FSceneViewFamily& in_view_family) override;
    void SetupView(FSceneViewFamily& in_view_family, FSceneView& in_view) override;
    void BeginRenderViewFamily(FSceneViewFamily& in_view_family) override;
    void PostRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& in_view, const FRenderTargetBindingSlots& render_targets, TRDGUniformBufferRef<FSceneTextureUniformParameters> scene_textures) override;
    void PrePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs) override;
    void PostRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& in_view_family) override;

protected:

    // It is possible for an FSceneViewExtensionBase instance to outlive its owner if IsActiveThisFrame_Internal(...)
    // returns true, so derived classes must return false after their owner has terminated them.
    virtual bool isInitialized() const = 0;

    // Only called if isInitialized() returns true.
    virtual bool shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const = 0;

    // Only called for views that derived classes choose to handle. The view family callbacks are called if derived
    // classes choose to handle any view in the view family.
    virtual void setupViewFamily(FSceneViewFamily& view_family) {};
    virtual void setupView(FSceneViewFamily& view_family, FSceneView& view) {};
    virtual void beginRenderViewFamily(FSceneViewFamily& view_family) {};
    virtual void postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets) {};
    virtual void prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs) {};
    virtual void postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family) {};

private:
    bool shouldHandleViewFamily(const FSceneViewFamily* view_family) const;
};
