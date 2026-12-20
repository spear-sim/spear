#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import math
import spear


class ViewportService(spear.Service):
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, console_service, cdo, config):
        assert sp_func_service.is_top_level_service()
        assert unreal_service.is_top_level_service()

        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            cdo=cdo,
            config=config)

        self._console_service = console_service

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
        only_align_pose=False):

        camera_sensor.K2_SetActorLocationAndRotation(NewLocation=viewport_desc["camera_location"], NewRotation=viewport_desc["camera_rotation"])

        if only_align_pose:
            return

        # Normalize camera_components to a list. If it is a dict, we save its keys, so we can normalize the per-component
        # inputs to lists in the same order.

        camera_components, camera_components_keys = self._normalize_components(components=camera_components)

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

        # normalize per-camera-component inputs to parallel lists of length len(camera_components)
        widths = self._normalize_per_component_input(values=widths, default_value=default_width, components=camera_components, components_keys=camera_components_keys)
        heights = self._normalize_per_component_input(values=heights, default_value=default_height, components=camera_components, components_keys=camera_components_keys)
        projection_types = self._normalize_per_component_input(values=projection_types, default_value=default_projection_type, components=camera_components, components_keys=camera_components_keys)
        fov_widths_degrees = self._normalize_per_component_input(values=fov_widths_degrees, default_value=default_fov_width_degrees, components=camera_components, components_keys=camera_components_keys)
        ortho_widths_world_units = self._normalize_per_component_input(values=ortho_widths_world_units, default_value=default_ortho_width_world_units, components=camera_components, components_keys=camera_components_keys)

        # scale down widths and heights if necessary to remain within Lumen's limits
        widths, heights = self._get_widths_and_heights_within_lumen_limits(camera_components=camera_components, widths=widths, heights=heights)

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
            "ortho_world_units_per_pixel": ortho_world_units_per_pixel}

    # All scene captures and viewports share a single scene texture extent, which is the largest extent that has been
    # requested recently (see FSceneTextureExtentState::Compute(...) in Engine/Source/Runtime/Renderer/Private/SceneTextures.cpp).
    # Lumen allocates a screen probe atlas whose size is proportional to this extent (see ScreenProbeAtlasBufferSize in
    # Engine/Source/Runtime/Renderer/Private/Lumen/LumenScreenProbeGather.cpp). If the atlas exceeds the maximum texture
    # dimension, Lumen clamps it, which leads to incorrect indirect lighting. So if any camera component uses Lumen and
    # exceeds Lumen's limits, we scale down all widths and heights by a common factor, which approximately preserves
    # each camera component's aspect ratio, and exactly preserves integer ratios between camera components (e.g., due to
    # spatial supersampling). We also round down to a multiple of 8 pixels, which is the granularity of the scene texture
    # extent (see QuantizeSceneBufferSize(...) in Engine/Source/Runtime/RenderCore/Private/RenderUtils.cpp).
    def _get_widths_and_heights_within_lumen_limits(self, camera_components, widths, heights):
        lumen_descs = [ self._get_lumen_desc(camera_component=camera_component) for camera_component in camera_components ]
        valid_lumen_descs = [ lumen_desc for lumen_desc in lumen_descs if lumen_desc is not None ]
        if len(valid_lumen_descs) == 0:
            return widths, heights

        max_extent_x = min([ lumen_desc["max_extent_x"] for lumen_desc in valid_lumen_descs ])
        max_extent_y = min([ lumen_desc["max_extent_y"] for lumen_desc in valid_lumen_descs ])
        if max(widths) <= max_extent_x and max(heights) <= max_extent_y:
            return widths, heights

        # We choose the number of 8-pixel blocks for the smallest width and height, and scale all other widths and
        # heights relative to the smallest ones using integer arithmetic, so integer ratios are preserved exactly.
        scale = min(max_extent_x/max(widths), max_extent_y/max(heights))
        min_width = min(widths)
        min_height = min(heights)
        num_blocks_x = math.floor(scale*min_width/8)
        num_blocks_y = math.floor(scale*min_height/8)
        assert num_blocks_x > 0
        assert num_blocks_y > 0
        scaled_widths = [ (w*num_blocks_x*8//min_width)//8*8 for w in widths ]
        scaled_heights = [ (h*num_blocks_y*8//min_height)//8*8 for h in heights ]

        names = [ self.unreal_service.get_stable_name_for_component(component=camera_component) for camera_component in camera_components ]
        max_name_length = max([ len(name) for name in names ])
        spear.log(f"WARNING: Scaling down camera components to keep Lumen's scene texture extent within {max_extent_x}x{max_extent_y}...")
        # Pad each Lumen field (including its trailing comma) to the widest field in its column, so the fields are aligned
        # across rows.
        lumen_keys = ["final_gather_quality", "downsample_factor", "max_resolution_per_probe"]
        lumen_field_lengths = { key: max([ len(f"{key}={lumen_desc[key]},") for lumen_desc in valid_lumen_descs ]) for key in lumen_keys }
        for name, w, h, scaled_w, scaled_h, lumen_desc in zip(names, widths, heights, scaled_widths, scaled_heights, lumen_descs):
            if lumen_desc is None:
                lumen_str = "Lumen: off"
            else:
                lumen_fields = [ f"{f'{key}={lumen_desc[key]},':<{lumen_field_lengths[key]}}" for key in lumen_keys ]
                lumen_str = "Lumen: " + " ".join(lumen_fields).rstrip().rstrip(",")
            spear.log(f"    {name:<{max_name_length}}  {f'{w}x{h}':>9} -> {f'{scaled_w}x{scaled_h}':<9}  ({lumen_str})")

        return scaled_widths, scaled_heights

    # Returns a dict describing Lumen's screen probe settings for a given camera component, including the maximum scene
    # texture extent (max_extent_x, max_extent_y) that Lumen can handle, or None if the camera component doesn't use Lumen. Scene captures only use Lumen if they explicitly override
    # DynamicGlobalIlluminationMethod (see SetupViewFamilyForSceneCapture(...) in Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp).
    # This function mirrors the code in Engine/Source/Runtime/Renderer/Private/Lumen/LumenScreenProbeGather.cpp that
    # computes ScreenProbeAtlasBufferSize, and the code in Engine/Source/Runtime/Renderer/Private/Lumen/LumenScreenProbe*.cpp
    # that allocates per-probe atlas textures (search for "ScreenProbeAtlasBufferSize *").
    def _get_lumen_desc(self, camera_component):
        post_process_settings = camera_component.PostProcessSettings.get()
        if not post_process_settings["bOverride_DynamicGlobalIlluminationMethod"] or post_process_settings["DynamicGlobalIlluminationMethod"] != "Lumen":
            return None

        # If the camera component overrides LumenFinalGatherQuality, then its value takes precedence. Otherwise, if the
        # camera component uses the scene's post-process volumes, we conservatively assume the largest value from any
        # enabled post-process volume that overrides LumenFinalGatherQuality, because we don't know which volumes will
        # affect the camera component. Otherwise, we assume the engine's default value.
        if post_process_settings["bOverride_LumenFinalGatherQuality"]:
            final_gather_quality = post_process_settings["LumenFinalGatherQuality"]
        else:
            final_gather_quality = 1.0
            if camera_component.bUseScenePostProcessVolumes.get():
                post_process_volumes = self.unreal_service.find_actors_by_class(uclass="APostProcessVolume")
                for post_process_volume in post_process_volumes:
                    post_process_volume_settings = post_process_volume.Settings.get()
                    if post_process_volume.bEnabled.get() and post_process_volume_settings["bOverride_LumenFinalGatherQuality"]:
                        final_gather_quality = max(final_gather_quality, post_process_volume_settings["LumenFinalGatherQuality"])

        reference_mode = self._console_service.get_cvar_as(name="r.Lumen.ScreenProbeGather.ReferenceMode", as_type=int)
        tracing_octahedron_resolution = self._console_service.get_cvar_as(name="r.Lumen.ScreenProbeGather.TracingOctahedronResolution", as_type=int)
        gather_octahedron_resolution_scale = self._console_service.get_cvar_as(name="r.Lumen.ScreenProbeGather.GatherOctahedronResolutionScale", as_type=float)
        gather_num_mips = self._console_service.get_cvar_as(name="r.Lumen.ScreenProbeGather.GatherNumMips", as_type=int)
        light_sample_resolution_xy = self._console_service.get_cvar_as(name="r.Lumen.ScreenProbeGather.LightSampleResolutionXY", as_type=int)
        brdf_octahedron_resolution = self._console_service.get_cvar_as(name="r.Lumen.ScreenProbeGather.ImportanceSample.BRDFOctahedronResolution", as_type=int)
        downsample_factor = self._console_service.get_cvar_as(name="r.Lumen.ScreenProbeGather.DownsampleFactor", as_type=int)
        adaptive_probe_allocation_fraction = self._console_service.get_cvar_as(name="r.Lumen.ScreenProbeGather.AdaptiveProbeAllocationFraction", as_type=float)

        # see LumenScreenProbeGather::GetTracingOctahedronResolution(...), LumenScreenProbeGather::GetGatherOctahedronResolution(...),
        # and LumenScreenProbeGather::GetScreenDownsampleFactor(...) in Engine/Source/Runtime/Renderer/Private/Lumen/LumenScreenProbeGather.cpp
        if reference_mode:
            tracing_octahedron_resolution = 32
            gather_octahedron_resolution = 8
            downsample_factor = 16
        else:
            tracing_octahedron_resolution = min(max(self._round_to_int(math.sqrt(max(final_gather_quality, 0.0))*tracing_octahedron_resolution), 4), 16)
            if gather_octahedron_resolution_scale >= 1.0:
                gather_octahedron_resolution = tracing_octahedron_resolution*self._round_to_int(gather_octahedron_resolution_scale)
            else:
                gather_octahedron_resolution = tracing_octahedron_resolution//self._round_to_int(1.0/max(gather_octahedron_resolution_scale, 0.1))
            if final_gather_quality >= 6.0:
                downsample_factor = downsample_factor//2
            downsample_factor = min(max(downsample_factor, 4), 64)

        gather_octahedron_resolution_with_border = gather_octahedron_resolution + 2*(1 << (gather_num_mips - 1))
        light_sample_resolution_xy = min(max(light_sample_resolution_xy, 1), 8)

        # Each per-probe atlas texture is (num_probes_x*r, num_probes_y*r) pixels, where r is a per-texture resolution,
        # num_probes_x = ceil(extent_x/downsample_factor), and num_probes_y = n + trunc(n*adaptive_probe_allocation_fraction)
        # for n = ceil(extent_y/downsample_factor). So we use the largest r across all per-probe atlas textures, and find
        # the largest num_probes_x and n that fit within the maximum texture dimension.
        max_resolution_per_probe = max(tracing_octahedron_resolution, gather_octahedron_resolution_with_border, light_sample_resolution_xy, brdf_octahedron_resolution)
        max_texture_dimension = 16384 # see GetMax2DTextureDimension() in Engine/Source/Runtime/RHI/Public/RHIGlobals.h
        max_num_probes = max_texture_dimension//max_resolution_per_probe
        max_n = max_num_probes
        while max_n + math.trunc(max_n*adaptive_probe_allocation_fraction) > max_num_probes:
            max_n -= 1

        # round down to a multiple of 8 pixels, because the scene texture extent is rounded up to a multiple of 8 pixels
        max_extent_x = max_num_probes*downsample_factor//8*8
        max_extent_y = max_n*downsample_factor//8*8

        return {
            "final_gather_quality": final_gather_quality,
            "downsample_factor": downsample_factor,
            "tracing_octahedron_resolution": tracing_octahedron_resolution,
            "gather_octahedron_resolution_with_border": gather_octahedron_resolution_with_border,
            "max_resolution_per_probe": max_resolution_per_probe,
            "max_extent_x": max_extent_x,
            "max_extent_y": max_extent_y}

    # see FGenericPlatformMath::RoundToInt32(...) in Engine/Source/Runtime/Core/Public/GenericPlatform/GenericPlatformMath.h
    def _round_to_int(self, value):
        return math.floor(value + 0.5)


class GameViewportService(ViewportService):
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, console_service, cdo, config):
        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            console_service=console_service,
            cdo=cdo,
            config=config)

        self._game_viewport_client = None

    def initialize(self):
        self._game_viewport_client = self.cdo.USpWorld.GetGameViewport()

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
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, console_service, cdo, config):
        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            console_service=console_service,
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
