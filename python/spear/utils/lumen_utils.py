#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import math
import spear


# All scene captures and viewports share a single scene texture extent, which is the largest extent that has been
# requested recently (see FSceneTextureExtentState::Compute(...) in Engine/Source/Runtime/Renderer/Private/SceneTextures.cpp).
# Lumen allocates a screen probe atlas whose size is proportional to this extent (see ScreenProbeAtlasBufferSize in
# Engine/Source/Runtime/Renderer/Private/Lumen/LumenScreenProbeGather.cpp). If the atlas would exceed the maximum
# texture dimension, Lumen increases its downsample factor, which degrades the quality of indirect lighting (see
# LumenScreenProbeGather::GetScreenDownsampleFactor(...) in the same file). So if any camera component uses Lumen and
# exceeds Lumen's limits, we scale down all widths and heights by a common factor, which approximately preserves each
# camera component's aspect ratio, and exactly preserves integer ratios between camera components (e.g., due to
# spatial supersampling). We also round down to a multiple of 8 pixels, which is the granularity of the scene texture
# extent (see QuantizeSceneBufferSize(...) in Engine/Source/Runtime/RenderCore/Private/RenderUtils.cpp).
def get_widths_and_heights_within_lumen_limits(unreal_service, console_service, camera_components, widths, heights):
    lumen_descs = [ _get_lumen_desc(unreal_service=unreal_service, console_service=console_service, camera_component=camera_component) for camera_component in camera_components ]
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

    names = [ unreal_service.get_stable_name_for_component(component=camera_component) for camera_component in camera_components ]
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
# texture extent (max_extent_x, max_extent_y) that Lumen can handle without degrading quality, or None if the
# camera component doesn't use Lumen. Scene captures only use Lumen if they explicitly override
# DynamicGlobalIlluminationMethod (see SetupViewFamilyForSceneCapture(...) in
# Engine/Source/Runtime/Renderer/Private/SceneCaptureRendering.cpp). This function mirrors the code in
# Engine/Source/Runtime/Renderer/Private/Lumen/LumenScreenProbeGather.cpp that computes ScreenProbeAtlasBufferSize,
# and the code in Engine/Source/Runtime/Renderer/Private/Lumen/LumenScreenProbe*.cpp that allocates per-probe atlas
# textures (search for "ScreenProbeAtlasBufferSize").
def _get_lumen_desc(unreal_service, console_service, camera_component):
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
            post_process_volumes = unreal_service.find_actors_by_class(uclass="APostProcessVolume")
            for post_process_volume in post_process_volumes:
                post_process_volume_settings = post_process_volume.Settings.get()
                if post_process_volume.bEnabled.get() and post_process_volume_settings["bOverride_LumenFinalGatherQuality"]:
                    final_gather_quality = max(final_gather_quality, post_process_volume_settings["LumenFinalGatherQuality"])

    reference_mode                     = console_service.get_cvar(name="r.Lumen.ScreenProbeGather.ReferenceMode")
    tracing_octahedron_resolution      = console_service.get_cvar(name="r.Lumen.ScreenProbeGather.TracingOctahedronResolution")
    gather_octahedron_resolution_scale = console_service.get_cvar(name="r.Lumen.ScreenProbeGather.GatherOctahedronResolutionScale")
    gather_num_mips                    = console_service.get_cvar(name="r.Lumen.ScreenProbeGather.GatherNumMips")
    brdf_octahedron_resolution         = console_service.get_cvar(name="r.Lumen.ScreenProbeGather.ImportanceSample.BRDFOctahedronResolution")
    downsample_factor                  = console_service.get_cvar(name="r.Lumen.ScreenProbeGather.DownsampleFactor")
    adaptive_probe_allocation_fraction = console_service.get_cvar(name="r.Lumen.ScreenProbeGather.AdaptiveProbeAllocationFraction")

    # see LumenScreenProbeGather::GetTracingOctahedronResolution(...), LumenScreenProbeGather::GetGatherOctahedronResolution(...),
    # and LumenScreenProbeGather::GetScreenDownsampleFactor(...) in Engine/Source/Runtime/Renderer/Private/Lumen/LumenScreenProbeGather.cpp
    if reference_mode:
        tracing_octahedron_resolution = 32
        gather_octahedron_resolution = 8
        downsample_factor = 16
        unclamped_downsample_factor = None
    else:
        tracing_octahedron_resolution = min(max(_round_up_to_power_of_two(math.trunc(math.sqrt(max(final_gather_quality, 0.0))*tracing_octahedron_resolution)), 4), 16)
        if gather_octahedron_resolution_scale >= 1.0:
            gather_octahedron_resolution = tracing_octahedron_resolution*_round_to_int(gather_octahedron_resolution_scale)
        else:
            gather_octahedron_resolution = tracing_octahedron_resolution//_round_to_int(1.0/max(gather_octahedron_resolution_scale, 0.1))
        if final_gather_quality >= 6.0:
            downsample_factor = downsample_factor//2
        unclamped_downsample_factor = downsample_factor
        downsample_factor = min(max(downsample_factor, 4), 64)

    gather_octahedron_resolution_with_border = gather_octahedron_resolution + 2*(1 << (gather_num_mips - 1))
    irradiance_probe_with_border_resolution = 8 # see IrradianceProbeWithBorderRes in Engine/Source/Runtime/Renderer/Private/Lumen/LumenScreenProbeGather.h
    max_texture_dimension = 16384 # see GetMax2DTextureDimension() in Engine/Source/Runtime/RHI/Public/RHIGlobals.h

    # Each per-probe atlas texture is (num_probes_x*r, num_probes_y*r) pixels, where r is a per-texture resolution,
    # num_probes_x = ceil(extent_x/downsample_factor), and num_probes_y = n + trunc(n*adaptive_probe_allocation_fraction)
    # for n = ceil(extent_y/downsample_factor). So we use the largest r across all per-probe atlas textures, and find
    # the largest num_probes_x and n that fit within the maximum texture dimension.
    max_resolution_per_probe = max(tracing_octahedron_resolution, gather_octahedron_resolution_with_border, brdf_octahedron_resolution, irradiance_probe_with_border_resolution)
    max_num_probes = max_texture_dimension//max_resolution_per_probe
    max_n = _get_max_value_before_adaptive_probe_allocation(max_value=max_num_probes, adaptive_probe_allocation_fraction=adaptive_probe_allocation_fraction)
    max_extent_x = max_num_probes*downsample_factor
    max_extent_y = max_n*downsample_factor

    # Outside of reference mode, if the scene texture extent is large enough, then
    # LumenScreenProbeGather::GetScreenDownsampleFactor(...) increases the downsample factor beyond the requested
    # value, which degrades quality and logs a warning. The engine computes min_downsample_factor =
    # max(4, round_up_to_power_of_two(max(ceil(extent_x*r/max_texture_dimension),
    # ceil(extent_y_with_adaptive_probes*r/max_texture_dimension)))), where r = tracing_octahedron_resolution + border,
    # and increases the downsample factor if min_downsample_factor > 4 and
    # min_downsample_factor > unclamped_downsample_factor. So we find the largest extent for which
    # min_downsample_factor <= max(4, p), where p is the largest power of two <= unclamped_downsample_factor.
    if unclamped_downsample_factor is not None:
        max_min_downsample_factor = 4
        if unclamped_downsample_factor >= 1:
            max_min_downsample_factor = max(max_min_downsample_factor, 1 << (unclamped_downsample_factor.bit_length() - 1))
        tracing_octahedron_resolution_with_border = tracing_octahedron_resolution + 2*(1 << (gather_num_mips - 1))
        max_extent_before_downsample_factor_increase = max_min_downsample_factor*max_texture_dimension//tracing_octahedron_resolution_with_border
        max_extent_x = min(max_extent_x, max_extent_before_downsample_factor_increase)
        max_extent_y = min(max_extent_y, _get_max_value_before_adaptive_probe_allocation(max_value=max_extent_before_downsample_factor_increase, adaptive_probe_allocation_fraction=adaptive_probe_allocation_fraction))

    # round down to a multiple of 8 pixels, because the scene texture extent is rounded up to a multiple of 8 pixels
    max_extent_x = max_extent_x//8*8
    max_extent_y = max_extent_y//8*8

    return {
        "final_gather_quality": final_gather_quality,
        "downsample_factor": downsample_factor,
        "tracing_octahedron_resolution": tracing_octahedron_resolution,
        "gather_octahedron_resolution_with_border": gather_octahedron_resolution_with_border,
        "max_resolution_per_probe": max_resolution_per_probe,
        "max_extent_x": max_extent_x,
        "max_extent_y": max_extent_y}

# see FGenericPlatformMath::RoundToInt32(...) in Engine/Source/Runtime/Core/Public/GenericPlatform/GenericPlatformMath.h
def _round_to_int(value):
    return math.floor(value + 0.5)

# Returns the largest n such that n + trunc(n*adaptive_probe_allocation_fraction) <= max_value, which mirrors the
# way LumenScreenProbeGather.cpp adds adaptive probes to the y dimension of ScreenProbeAtlasBufferSize.
def _get_max_value_before_adaptive_probe_allocation(max_value, adaptive_probe_allocation_fraction):
    n = min(max_value, math.floor((max_value + 1)/(1.0 + adaptive_probe_allocation_fraction)))
    while n + math.trunc(n*adaptive_probe_allocation_fraction) > max_value:
        n -= 1
    return n

# see FGenericPlatformMath::RoundUpToPowerOfTwo(...) in Engine/Source/Runtime/Core/Public/GenericPlatform/GenericPlatformMath.h
def _round_up_to_power_of_two(value):
    return 1 << (max(value, 1) - 1).bit_length()
