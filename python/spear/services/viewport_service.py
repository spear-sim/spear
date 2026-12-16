#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import math
import spear


class ViewportService(spear.Service):
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, cdo, config):
        assert sp_func_service.is_top_level_service()
        assert unreal_service.is_top_level_service()

        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            cdo=cdo,
            config=config)

    def align_camera_with_viewport(
        self,
        camera_sensor,
        camera_components,
        viewport_desc,
        widths=None,
        heights=None,
        projection_types=None,
        fov_widths_degrees=None,
        ortho_widths_world_units=None,
        post_processing_components=None,
        post_processing_volumes=None,
        only_align_pose=False):

        camera_sensor.K2_SetActorLocationAndRotation(NewLocation=viewport_desc["camera_location"], NewRotation=viewport_desc["camera_rotation"])

        if only_align_pose:
            return

        # Normalize camera_components and post_processing_components to lists. If either is a dict, we save its keys, so
        # we can normalize the corresponding per-component inputs to lists in the same order.

        camera_components, camera_components_keys = self._normalize_components(components=camera_components)
        post_processing_components, post_processing_components_keys = self._normalize_components(components=post_processing_components)

        # get default values from viewport_desc

        default_width = viewport_desc["viewport_size_x"]
        default_height = viewport_desc["viewport_size_y"]

        if viewport_desc["is_perspective"]:
            default_projection_type = "Perspective"
        else:
            default_projection_type = "Orthographic"

        # The default horizontal FOV can't be a single value, because it depends on each camera component's aspect
        # ratio. So default_fov_width_degrees is None, which tells the loop below to compute the horizontal FOV from
        # default_fov_height_degrees and the camera component's width and height. So, if the user passes in
        # fov_widths_degrees, those will be forwarded directly to each camera component, but if the user doesn't pass
        # in fov_widths_degrees, then we will align the camera component's vertical FOV with the viewport's vertical
        # FOV.
        default_fov_width_degrees = None
        default_fov_height_degrees = viewport_desc["fov_y_degrees"]

        default_ortho_width_world_units = viewport_desc["ortho_width_x_world_units"]

        if len(viewport_desc["post_process_volumes"]) == 1:
            default_post_processing_volume = viewport_desc["post_process_volumes"][0]
        else:
            default_post_processing_volume = None

        # normalize per-camera-component inputs to parallel lists of length len(camera_components)
        widths = self._normalize_per_component_input(values=widths, default_value=default_width, components=camera_components, components_keys=camera_components_keys)
        heights = self._normalize_per_component_input(values=heights, default_value=default_height, components=camera_components, components_keys=camera_components_keys)
        projection_types = self._normalize_per_component_input(values=projection_types, default_value=default_projection_type, components=camera_components, components_keys=camera_components_keys)
        fov_widths_degrees = self._normalize_per_component_input(values=fov_widths_degrees, default_value=default_fov_width_degrees, components=camera_components, components_keys=camera_components_keys)
        ortho_widths_world_units = self._normalize_per_component_input(values=ortho_widths_world_units, default_value=default_ortho_width_world_units, components=camera_components, components_keys=camera_components_keys)

        # normalize per-post-processing-component inputs to parallel lists of length len(post_processing_components)
        post_processing_volumes = self._normalize_per_component_input(values=post_processing_volumes, default_value=default_post_processing_volume, components=post_processing_components, components_keys=post_processing_components_keys)

        # configure camera components
        for camera_component, w, h, projection_type, fov_width_degrees, ortho_width_world_units in zip(camera_components, widths, heights, projection_types, fov_widths_degrees, ortho_widths_world_units):
            camera_component.Width = w
            camera_component.Height = h
            camera_component.ProjectionType = projection_type
            if projection_type == "Perspective":
                if fov_width_degrees is None:
                    assert default_fov_height_degrees is not None
                    aspect_ratio_x_over_y = w/h
                    fov_y_half_radians = default_fov_height_degrees*math.pi/360.0
                    fov_width_degrees = math.atan(math.tan(fov_y_half_radians)*aspect_ratio_x_over_y)*360.0/math.pi
                camera_component.FOVAngle = fov_width_degrees         # see Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp for FOVAngle conventions
            elif projection_type == "Orthographic":
                assert ortho_width_world_units is not None
                camera_component.OrthoWidth = ortho_width_world_units # see Engine/Source/Runtime/Engine/Classes/Components/SceneCaptureComponent2D.h for OrthoWidth conventions
            else:
                assert False

        # apply post-processing settings
        for post_processing_component, post_processing_volume in zip(post_processing_components, post_processing_volumes):
            assert post_processing_volume is not None
            post_processing_component.PostProcessSettings = post_processing_volume.Settings.get()

    # components can be None (no components), a single component, a list, or a dict. Returns a list of components, and
    # the dict's keys in the same order (or None if components wasn't passed in as a dict).
    def _normalize_components(self, components):
        if components is None:
            return [], None
        elif isinstance(components, dict):
            return list(components.values()), list(components.keys())
        elif isinstance(components, list):
            return components, None
        else:
            return [components], None

    # values can be None (use default_value for all components), a single value (use it for all components), a list
    # (one value per component, only if components was passed in as a list), or a dict (a subset of components_keys, use
    # default_value for missing keys, only if components was passed in as a dict).
    def _normalize_per_component_input(self, values, default_value, components, components_keys):
        if values is None:
            values = default_value
        if isinstance(values, dict):
            assert components_keys is not None
            assert set(values.keys()).issubset(components_keys)
            values = [ values.get(key, default_value) for key in components_keys ]
        elif isinstance(values, list):
            assert components_keys is None
        else:
            values = [values]*len(components)
        assert len(values) == len(components)
        return values

    # This is the only place where we break from UE's naming conventions. fov_x_degrees_internal and
    # aspect_ratio_x_over_y_internal are UE's horizontal FOV and aspect ratio. If the viewport's aspect ratio is
    # different, UE keeps the vertical FOV that they imply, so we compute fov_x_degrees and fov_y_degrees for the
    # viewport's actual aspect ratio.
    def _get_viewport_desc(self, viewport_size_x, viewport_size_y, camera_location, camera_rotation, is_perspective, aspect_ratio_x_over_y_internal, fov_x_degrees_internal, ortho_width_x_world_units):
        aspect_ratio_x_over_y = viewport_size_x/viewport_size_y

        if is_perspective:
            fov_x_half_radians_internal = fov_x_degrees_internal*math.pi/360.0
            fov_y_half_radians = math.atan(math.tan(fov_x_half_radians_internal)/aspect_ratio_x_over_y_internal)
            fov_x_half_radians = math.atan(math.tan(fov_y_half_radians)*aspect_ratio_x_over_y)
            fov_x_degrees = fov_x_half_radians*360.0/math.pi
            fov_y_degrees = fov_y_half_radians*360.0/math.pi
            ortho_world_units_per_pixel = None
        else:
            fov_x_degrees_internal = None
            aspect_ratio_x_over_y_internal = None
            fov_x_degrees = None
            fov_y_degrees = None
            ortho_world_units_per_pixel = ortho_width_x_world_units/viewport_size_x

        return {
            "viewport_size_x": viewport_size_x,
            "viewport_size_y": viewport_size_y,
            "camera_location": camera_location,
            "camera_rotation": camera_rotation,
            "aspect_ratio_x_over_y": aspect_ratio_x_over_y,
            "is_perspective": is_perspective,
            "fov_x_degrees": fov_x_degrees,
            "fov_y_degrees": fov_y_degrees,
            "aspect_ratio_x_over_y_internal": aspect_ratio_x_over_y_internal,
            "fov_x_degrees_internal": fov_x_degrees_internal,
            "ortho_width_x_world_units": ortho_width_x_world_units,
            "ortho_world_units_per_pixel": ortho_world_units_per_pixel,
            "post_process_volumes": self.unreal_service.find_actors_by_class(uclass="APostProcessVolume")}


class GameViewportService(ViewportService):
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, cdo, config):
        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            cdo=cdo,
            config=config)

        self._game_viewport_client = None

    def initialize(self):
        self._game_viewport_client = self.cdo.USpWorld.GetGameViewport(World=spear.to_handle(obj=self.get_world()))

    def get_current_viewport_desc(self, only_get_pose=False):
        player_controller = self.cdo.UGameplayStatics.GetPlayerController(PlayerIndex=0)
        pov = player_controller.PlayerCameraManager.ViewTarget.POV.get()

        if only_get_pose:
            return {
                "camera_location": pov["Location"],
                "camera_rotation": pov["Rotation"]}

        else:
            viewport_size = self.cdo.USpGameViewportClient.GetViewportSize(GameViewportClient=self._game_viewport_client, as_dict=True)["ViewportSize"]
            is_perspective = pov["ProjectionMode"] == "Perspective"

            if is_perspective:
                ortho_width_x_world_units = None
            else:
                ortho_width_x_world_units = pov["OrthoWidth"] # see Engine/Source/Runtime/Engine/Classes/Camera/CameraTypes.h for OrthoWidth conventions

            return self._get_viewport_desc(
                viewport_size_x=viewport_size["X"],
                viewport_size_y=viewport_size["Y"],
                camera_location=pov["Location"],
                camera_rotation=pov["Rotation"],
                is_perspective=is_perspective,
                aspect_ratio_x_over_y_internal=pov["AspectRatio"], # see Engine/Source/Runtime/Engine/Classes/Camera/CameraTypes.h for AspectRatio conventions
                fov_x_degrees_internal=pov["FOV"],                 # see Engine/Source/Runtime/Engine/Classes/Camera/CameraTypes.h for FOV conventions
                ortho_width_x_world_units=ortho_width_x_world_units)

    # We prefer UGameViewportClient::bDisableWorldRendering over disabling the hidden "Rendering" show flag (see
    # EditorViewportService.set_viewport_rendering_enabled(...)), because bDisableWorldRendering clears the viewport to
    # black, whereas disabling the show flag leaves the back buffer uncleared, which causes the viewport to flicker.
    # Note that USpSceneCaptureComponent2D doesn't rely on the viewport to render its captures, so it is unaffected by
    # bDisableWorldRendering (see USpSceneCaptureComponent2D::worldTickEndHandler(...)).
    def set_viewport_rendering_enabled(self, enabled):
        self.cdo.USpGameViewportClient.SetDisableWorldRendering(GameViewportClient=self._game_viewport_client, bDisableWorldRendering=not enabled)


class EditorViewportService(ViewportService):
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, cdo, config):
        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            cdo=cdo,
            config=config)

    def get_current_viewport_desc(self, only_get_pose=False):
        viewport_client_descs = self.cdo.USpEditorEngine.GetLevelViewportClientDescs()
        current_editing_descs = [ desc for desc in viewport_client_descs if desc["bIsCurrentLevelEditing"] ]
        assert len(current_editing_descs) == 1
        current_editing_desc = current_editing_descs[0]

        if only_get_pose:
            return {
                "camera_location": current_editing_desc["CameraLocation"],
                "camera_rotation": current_editing_desc["CameraRotation"]}

        else:
            is_perspective = current_editing_desc["bIsPerspective"]

            # The editor viewport doesn't have an OrthoWidth, so we compute the world-space width of the viewport the
            # same way as FEditorViewportClient::CalcSceneView(...). This width matches the semantics of
            # UCameraComponent::OrthoWidth.
            if is_perspective:
                ortho_width_x_world_units = None
            else:
                ortho_width_x_world_units = current_editing_desc["OrthoUnitsPerPixel"]*current_editing_desc["ViewportSize"]["X"] # see Engine/Source/Editor/UnrealEd/Public/EditorViewportClient.h for OrthoUnitsPerPixel conventions

            return self._get_viewport_desc(
                viewport_size_x=current_editing_desc["ViewportSize"]["X"],
                viewport_size_y=current_editing_desc["ViewportSize"]["Y"],
                camera_location=current_editing_desc["CameraLocation"],
                camera_rotation=current_editing_desc["CameraRotation"],
                is_perspective=is_perspective,
                aspect_ratio_x_over_y_internal=current_editing_desc["AspectRatio"], # see Engine/Source/Editor/UnrealEd/Public/EditorViewportClient.h for AspectRatio conventions
                fov_x_degrees_internal=current_editing_desc["ViewFOV"],             # see Engine/Source/Editor/UnrealEd/Public/EditorViewportClient.h for FOV conventions
                ortho_width_x_world_units=ortho_width_x_world_units)

    # The editor viewport doesn't have an equivalent to UGameViewportClient::bDisableWorldRendering, so we disable the
    # hidden "Rendering" show flag instead, which causes FDeferredShadingSceneRenderer::Render(...) to return early. We
    # prefer this approach over disabling realtime mode, because disabling realtime mode would also prevent actors and
    # components from ticking in the editor world (see UEditorEngine::Tick(...) in Engine/Source/Editor/UnrealEd/Private/EditorEngine.cpp),
    # and the viewport would still render whenever it is invalidated (e.g., when the mouse moves over the viewport).
    # Note that USpSceneCaptureComponent2D doesn't rely on the viewport to render its captures, so it is unaffected by
    # either approach (see USpSceneCaptureComponent2D::worldTickEndHandler(...)).
    # Unlike the game viewport, the editor viewport doesn't flicker when the "Rendering" show flag is disabled, but
    # overlays (e.g., the axes indicator) are still drawn on top of the uncleared viewport. The level editor saves
    # each viewport's show flags to EditorPerProjectUserSettings.ini, so InitializeEngineService re-enables the
    # "Rendering" show flag at startup in case the user forgot to re-enable rendering before exiting the editor.
    def set_viewport_rendering_enabled(self, enabled):
        viewport_client_descs = self.cdo.USpEditorEngine.GetLevelViewportClientDescs()
        for desc in viewport_client_descs:
            self.cdo.USpLevelEditorViewportClient.SetEngineShowFlags(LevelEditorViewportClient=desc["Ptr"], EngineShowFlagsSettings=[{"ShowFlagName": "Rendering", "Enabled": enabled}])
