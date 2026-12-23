//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <concepts> // std::convertible_to, std::default_initializable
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
// CViewFilter is satisfied by types that can be used as the TViewFilter argument of TSpSceneViewExtension. We can't
// check initialize(...) here, because its arguments depend on the filter.
//

template <typename TViewFilter>
concept CViewFilter =
    std::default_initializable<TViewFilter> &&
    requires (TViewFilter view_filter, const FSceneViewFamily* view_family, const FSceneView* view) {
        { view_filter.terminate() };
        { view_filter.shouldHandleView(view_family, view) } -> std::convertible_to<bool>;
    };

//
// TSpSceneViewExtension forwards the FSceneViewExtensionBase callbacks that we need to a TViewHandler object, but only
// for the views that a TViewFilter object selects, so the views that are handled (determined by TViewFilter, e.g., CaptureViewFilter)
// and how they are handled (determined by TViewHandler) can vary independently. The view family callbacks are forwarded
// if TViewFilter selects any view in the view family. TViewHandler can implement any subset of the following callbacks,
// and callbacks that TViewHandler doesn't implement, or that aren't accessible to TSpSceneViewExtension, are ignored:
//
//     void setupViewFamily(FSceneViewFamily& view_family)
//     void setupView(FSceneViewFamily& view_family, FSceneView& view)
//     void beginRenderViewFamily(FSceneViewFamily& view_family)
//     void postRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& view, const FRenderTargetBindingSlots& render_targets)
//     void prePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs)
//     void postRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& view_family)
//
// TSpSceneViewExtension objects must be explicitly initialized and terminated to prevent them from acting after the
// entity that created them has been destroyed. For example, a scene capture component can handle its own views with a
// UMyHandler object as follows:
//
//     TSharedPtr<TSpSceneViewExtension<CaptureViewFilter, UMyHandler>> scene_view_extension =
//         FSceneViewExtensions::NewExtension<TSpSceneViewExtension<CaptureViewFilter, UMyHandler>>();
//     scene_view_extension->initialize(handler, scene_capture_component);
//

// Evaluates expression only if it is valid, i.e., if it would compile. Only used in TSpSceneViewExtension.
#define SP_EVALUATE_IF_VALID_AT_COMPILE_TIME(expression) if constexpr (requires { expression; }) { expression; }

template <CViewFilter TViewFilter, typename TViewHandler>
class TSpSceneViewExtension : public FSceneViewExtensionBase
{
public:
    TSpSceneViewExtension(const FAutoRegister& auto_register) : FSceneViewExtensionBase(auto_register)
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
        SP_ASSERT(!initialized_);
        SP_ASSERT(handler);
        handler_ = handler;
        view_filter_.initialize(std::forward<TArgs>(args)...);
        initialized_ = true;
    }

    void terminate()
    {
        SP_ASSERT(initialized_);
        initialized_ = false;
        view_filter_.terminate();
        handler_ = nullptr;
    }

    // FSceneViewExtensionBase interface

    bool IsActiveThisFrame_Internal(const FSceneViewExtensionContext& context) const override
    {
        return initialized_;
    }

    void SetupViewFamily(FSceneViewFamily& in_view_family) override
    {
        if (shouldHandleViewFamily(&in_view_family)) {
            SP_EVALUATE_IF_VALID_AT_COMPILE_TIME(getHandler()->setupViewFamily(in_view_family));
        }
    }

    void SetupView(FSceneViewFamily& in_view_family, FSceneView& in_view) override
    {
        if (shouldHandleView(&in_view_family, &in_view)) {
            SP_EVALUATE_IF_VALID_AT_COMPILE_TIME(getHandler()->setupView(in_view_family, in_view));
        }
    }

    void BeginRenderViewFamily(FSceneViewFamily& in_view_family) override
    {
        if (shouldHandleViewFamily(&in_view_family)) {
            SP_EVALUATE_IF_VALID_AT_COMPILE_TIME(getHandler()->beginRenderViewFamily(in_view_family));
        }
    }

    void PostRenderBasePassDeferred_RenderThread(FRDGBuilder& graph_builder, FSceneView& in_view, const FRenderTargetBindingSlots& render_targets, TRDGUniformBufferRef<FSceneTextureUniformParameters> scene_textures) override
    {
        if (shouldHandleView(in_view.Family, &in_view)) {
            SP_EVALUATE_IF_VALID_AT_COMPILE_TIME(getHandler()->postRenderBasePassDeferred_RenderThread(graph_builder, in_view, render_targets));
        }
    }

    void PrePostProcessPass_RenderThread(FRDGBuilder& graph_builder, const FSceneView& view, const FPostProcessingInputs& inputs) override
    {
        if (shouldHandleView(view.Family, &view)) {
            SP_EVALUATE_IF_VALID_AT_COMPILE_TIME(getHandler()->prePostProcessPass_RenderThread(graph_builder, view, inputs));
        }
    }

    void PostRenderViewFamily_RenderThread(FRDGBuilder& graph_builder, FSceneViewFamily& in_view_family) override
    {
        if (shouldHandleViewFamily(&in_view_family)) {
            SP_EVALUATE_IF_VALID_AT_COMPILE_TIME(getHandler()->postRenderViewFamily_RenderThread(graph_builder, in_view_family));
        }
    }

private:
    bool shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const
    {
        return initialized_ && view_filter_.shouldHandleView(view_family, view);
    }

    bool shouldHandleViewFamily(const FSceneViewFamily* view_family) const
    {
        SP_ASSERT(view_family);

        if (!initialized_) {
            return false;
        }

        for (int i = 0; i < view_family->Views.Num(); i++) {
            const FSceneView* view = view_family->Views[i];
            if (view_filter_.shouldHandleView(view_family, view)) {
                return true;
            }
        }
        return false;
    }

    TViewHandler* getHandler() const { SP_ASSERT(handler_); return handler_; }

    bool initialized_ = false;
    TViewHandler* handler_ = nullptr;
    TViewFilter view_filter_;
};

#undef SP_EVALUATE_IF_VALID_AT_COMPILE_TIME

//
// CaptureViewFilter selects the views of a single USceneCaptureComponent, i.e., the views whose view states belong to
// the component.
//

class CaptureViewFilter
{
public:
    void initialize(USceneCaptureComponent* scene_capture_component);
    void terminate();

    // Only called between initialize(...) and terminate().
    bool shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const;

private:
    USceneCaptureComponent* scene_capture_component_ = nullptr;
};

//
// ViewportViewFilter selects the viewport views of a single scene, i.e., views of the scene that aren't scene captures,
// reflection captures, or planar reflections.
//

class ViewportViewFilter
{
public:
    void initialize(FSceneInterface* scene);
    void terminate();

    // Only called between initialize(...) and terminate().
    bool shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const;

private:
    FSceneInterface* scene_ = nullptr;
};
