//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#include "SpCore/SpSceneViewExtension.h"

#include <Components/SceneCaptureComponent.h>
#include <Containers/IndirectArray.h>
#include <HAL/Platform.h>    // int32, uint32
#include <SceneManagement.h> // FSceneViewStateInterface
#include <SceneTypes.h>      // FSceneViewStateReference
#include <SceneView.h>       // FSceneView, FSceneViewFamily

#include "SpCore/Assert.h"
#include "SpCore/Std.h"

//
// CaptureViewFilter
//

void CaptureViewFilter::initialize(USceneCaptureComponent* scene_capture_component)
{
    SP_ASSERT(scene_capture_component);
    scene_capture_component_ = scene_capture_component;
}

void CaptureViewFilter::terminate()
{
    scene_capture_component_ = nullptr;
}

bool CaptureViewFilter::shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const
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
// ViewportViewFilter
//

void ViewportViewFilter::initialize(FSceneInterface* scene)
{
    SP_ASSERT(scene);
    scene_ = scene;
}

void ViewportViewFilter::terminate()
{
    scene_ = nullptr;
}

bool ViewportViewFilter::shouldHandleView(const FSceneViewFamily* view_family, const FSceneView* view) const
{
    SP_ASSERT(view_family);
    SP_ASSERT(view);
    SP_ASSERT(scene_);

    return view_family->Scene == scene_ && !view->bIsSceneCapture && !view->bIsReflectionCapture && !view->bIsPlanarReflection;
}
