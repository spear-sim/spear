//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <concepts> // std::derived_from
#include <utility>  // std::forward

#include <RenderGraphFwd.h>        // TRDGUniformBufferRef
#include <SceneTexturesConfig.h>   // FSceneTextureUniformParameters
#include <SceneView.h>             // FSceneView, FSceneViewFamily
#include <SceneViewExtension.h>    // FAutoRegister, FSceneViewExtensionBase, FSceneViewExtensionContext
#include <ShaderParameterMacros.h> // FRenderTargetBindingSlots

#include "SpCore/Assert.h"
#include "SpCore/Log.h"

class FRDGBuilder;
class FSceneInterface;
class USceneCaptureComponent;
struct FPostProcessingInputs;

//
// FSpSceneViewExtension forwards the FSceneViewExtensionBase callbacks that we need to derived classes, but only for
// the views that derived classes choose to handle, see shouldHandleView(...). For example, FSpCaptureViewExtension (see
// below) handles the views of a single USceneCaptureComponent, and FSpViewportViewExtension handles the viewport views
// of a single scene.
//

class FSpSceneViewExtension : public FSceneViewExtensionBase
{
public:
    FSpSceneViewExtension(const FAutoRegister& auto_register) : FSceneViewExtensionBase(auto_register) {}

    // FSceneViewExtensionBase interface
    bool IsActiveThisFrame_Internal(const FSceneViewExtensionContext& context) const override;
    void SetupViewFamily(FSceneViewFamily& in_view_family) override;
    void SetupView(FSceneViewFamily& in_view_family, FSceneView& in_view) override;
    void BeginRenderViewFamily(FSceneViewFamily& in_view_family) override;
    void PostRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& in_view, const FRenderTargetBindingSlots& render_targets, TRDGUniformBufferRef<FSceneTextureUniformParameters> scene_textures) override;
    void PrePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs) override;
    void PostRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& in_view_family) override;

protected:

    // FSpSceneViewExtension objects must be explicitly initialized and terminated to prevent them from acting after the
    // entity that created them has been destroyed. Derived classes call initialize() and terminate() from their own
    // initialize(...) and terminate() functions.
    void initialize() { SP_ASSERT(!initialized_); initialized_ = true; }
    void terminate() { SP_ASSERT(initialized_); initialized_ = false; }

    // Only called between initialize() and terminate().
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
    bool isInitialized() const { return initialized_; }
    bool shouldHandleViewFamily(const FSceneViewFamily* view_family) const;

    bool initialized_ = false;
};

//
// FSpCaptureViewExtension handles the views of a single USceneCaptureComponent, i.e., the views whose view states
// belong to the component.
//

class FSpCaptureViewExtension : public FSpSceneViewExtension
{
public:
    FSpCaptureViewExtension(const FAutoRegister& auto_register) : FSpSceneViewExtension(auto_register) {}

    void initialize(USceneCaptureComponent* scene_capture_component);
    void terminate();

protected:
    bool shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const override;

private:
    USceneCaptureComponent* scene_capture_component_ = nullptr;
};

//
// FSpViewportViewExtension handles the viewport views of a single scene, i.e., views of the scene that aren't scene
// captures, reflection captures, or planar reflections.
//

class FSpViewportViewExtension : public FSpSceneViewExtension
{
public:
    FSpViewportViewExtension(const FAutoRegister& auto_register) : FSpSceneViewExtension(auto_register) {}

    void initialize(FSceneInterface* scene);
    void terminate();

protected:
    bool shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const override;

private:
    FSceneInterface* scene_ = nullptr;
};

//
// TSpSceneViewExtension forwards the callbacks of TViewFilter to a TViewHandler object, so the views that are handled
// (determined by TViewFilter, e.g., FSpCaptureViewExtension) and how they are handled (determined by TViewHandler) can
// vary independently. TViewHandler can implement any subset of the callbacks declared in FSpSceneViewExtension, e.g., setupViewFamily(...),
// setupView(...), etc. Callbacks that TViewHandler doesn't implement, or that aren't accessible to TSpSceneViewExtension,
// are ignored. For example, a scene capture component can handle its own views with a UMyHandler object as follows:
//
//     TSharedPtr<TSpSceneViewExtension<FSpCaptureViewExtension, UMyHandler>> scene_view_extension =
//         FSceneViewExtensions::NewExtension<TSpSceneViewExtension<FSpCaptureViewExtension, UMyHandler>>();
//     scene_view_extension->initialize(handler, scene_capture_component);
//

// Evaluates expression only if it is valid, i.e., if it would compile. Only used in TSpSceneViewExtension.
#define SP_EVALUATE_IF_VALID(expression) if constexpr (requires { expression; }) { expression; }

template <typename TViewFilter, typename TViewHandler> requires std::derived_from<TViewFilter, FSpSceneViewExtension>
class TSpSceneViewExtension : public TViewFilter
{
public:
    TSpSceneViewExtension(const FAutoRegister& auto_register) : TViewFilter(auto_register)
    {
        SP_LOG_CURRENT_FUNCTION();
    }

    ~TSpSceneViewExtension() override
    {
        SP_LOG_CURRENT_FUNCTION();
    }

    // The remaining arguments are forwarded to TViewFilter::initialize(...).
    template <typename... TArgs>
    void initialize(TViewHandler* handler, TArgs&&... args)
    {
        SP_ASSERT(handler);
        handler_ = handler;
        TViewFilter::initialize(std::forward<TArgs>(args)...);
    }

    void terminate()
    {
        TViewFilter::terminate();
        handler_ = nullptr;
    }

protected:
    void setupViewFamily(FSceneViewFamily& view_family) override
    {
        SP_EVALUATE_IF_VALID(getHandler()->setupViewFamily(view_family));
    }

    void setupView(FSceneViewFamily& view_family, FSceneView& view) override
    {
        SP_EVALUATE_IF_VALID(getHandler()->setupView(view_family, view));
    }

    void beginRenderViewFamily(FSceneViewFamily& view_family) override
    {
        SP_EVALUATE_IF_VALID(getHandler()->beginRenderViewFamily(view_family));
    }

    void postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets) override
    {
        SP_EVALUATE_IF_VALID(getHandler()->postRenderBasePassDeferred_RenderThread(graph_builder, view, render_targets));
    }

    void prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs) override
    {
        SP_EVALUATE_IF_VALID(getHandler()->prePostProcessPass_RenderThread(graph_builder, view, inputs));
    }

    void postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family) override
    {
        SP_EVALUATE_IF_VALID(getHandler()->postRenderViewFamily_RenderThread(graph_builder, view_family));
    }

private:
    TViewHandler* getHandler() const { SP_ASSERT(handler_); return handler_; }

    TViewHandler* handler_ = nullptr;
};

#undef SP_EVALUATE_IF_VALID
