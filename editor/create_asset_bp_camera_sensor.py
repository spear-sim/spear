#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import posixpath
import spear
import unreal


width = 512
height = 512
fov_angle = 90.0
spatial_supersampling_factor = 2

# Lighting-only render settings for components that set use_sp_lighting_only_rendering. We set
# FSpLightingOnlyRenderSettings::bKeepMaterialAO, so SpLightingOnlyRenderer keeps material AO. We also set
# FSpLightingOnlyRenderSettings::TranslucentOpacityThreshold to 1.0, which discards every translucent pixel, so the
# surfaces behind them are lit instead, which more closely resembles Unreal's lighting-only rendering.
sp_lighting_only_render_settings = unreal.SpLightingOnlyRenderSettings()
sp_lighting_only_render_settings.set_editor_property(name="keep_material_ao", value=True)
sp_lighting_only_render_settings.set_editor_property(name="translucent_opacity_threshold", value=1.0)

engine_show_flag_settings = {}

#
# Show flags for specific components
#

# final_tone_curve_hdr

engine_show_flag_settings["final_tone_curve_hdr"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=True)
]

# diffuse_and_specular

engine_show_flag_settings["diffuse_and_specular"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False)
]

# diffuse_only

engine_show_flag_settings["diffuse_only"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Specular", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False)
]

# hit_proxy_ids == disable_all + HitProxies=True

engine_show_flag_settings["hit_proxy_ids"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientCubemap", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientOcclusion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Atmosphere", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Bloom", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="CameraImperfections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ColorGrading", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DepthOfField", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DistanceFieldAO", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DynamicShadows", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="EyeAdaptation", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Fog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Grain", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HighResScreenshotMask", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HitProxies", enabled=True),
    unreal.EngineShowFlagsSetting(show_flag_name="HMDDistortion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="IndirectLightingCache", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LensFlares", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightFunctions", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Lighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightShafts", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LocalExposure", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenGlobalIllumination", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MegaLights", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MotionBlur", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="OnScreenDebug", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="PostProcessing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="PostProcessMaterial", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ReflectionEnvironment", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenPercentage", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenSpaceReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SeparateTranslucency", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ShaderPrint", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SkyLighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="StereoRendering", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TexturedLightProfiles", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ToneCurve", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Tonemapper", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Vignette", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VirtualShadowMapPersistentData", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricFog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricLightmap", enabled=False)
]

# lighting_only

#
# Matches the editor's Lighting Only view mode, which disables Materials (see FEngineShowFlags::ApplyViewMode(...) in
# Engine/Source/Runtime/Engine/Private/ShowFlags.cpp). Disabling Materials replaces all lit opaque and masked materials
# with an opaque default lit material (see ApplyViewModeOverrides(...) in Engine/Source/Runtime/Engine/Private/PrimitiveDrawingUtils.cpp),
# so masked materials render as plain unmasked geometry, and materials that use a subsurface profile (e.g., skin) don't
# keep their base color.
#

engine_show_flag_settings["lighting_only"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightingOnlyOverride", enabled=True),
    unreal.EngineShowFlagsSetting(show_flag_name="Materials", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False)
]

# lighting_only_diffuse_color == disable_all_except_post_processing_material + LightingOnlyOverride=True + Materials=False (see lighting_only)

engine_show_flag_settings["lighting_only_diffuse_color"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientCubemap", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientOcclusion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Atmosphere", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Bloom", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="CameraImperfections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ColorGrading", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DepthOfField", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DistanceFieldAO", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DynamicShadows", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="EyeAdaptation", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Fog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Grain", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HighResScreenshotMask", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HitProxies", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HMDDistortion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="IndirectLightingCache", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LensFlares", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightFunctions", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Lighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightingOnlyOverride", enabled=True),
    unreal.EngineShowFlagsSetting(show_flag_name="LightShafts", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LocalExposure", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenGlobalIllumination", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Materials", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MegaLights", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MotionBlur", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="OnScreenDebug", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ReflectionEnvironment", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenPercentage", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenSpaceReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SeparateTranslucency", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ShaderPrint", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SkyLighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="StereoRendering", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TexturedLightProfiles", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ToneCurve", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Tonemapper", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Vignette", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VirtualShadowMapPersistentData", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricFog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricLightmap", enabled=False)
]

# sp_lighting_only == lighting_only - Materials=False + Translucency=False

#
# For components that set use_sp_lighting_only_rendering, USpSceneCaptureComponent2D renders LightingOnlyOverride with
# SpLightingOnlyRenderer instead of Unreal's default lighting-only path. We don't disable Materials, so masked materials
# keep their opacity masks. LightingOnlyOverride makes Unreal's renderer replace the diffuse color, but not the base
# color stored in the GBuffer, and the subsurface recombine pass reads the stored base color directly, so materials that
# use a subsurface profile (e.g., skin) would keep their base color. So SpLightingOnlyRenderer also overwrites the
# stored base color after the base pass, see SpLightingOnlyRenderer::overwriteGBufferMaterialsWithLightingOnlyMaterial_RenderThread(...).
# Unreal's renderer lights translucent surfaces in a separate forward pass, with different lighting than opaque
# surfaces, and blends them with the surfaces behind them, so we disable Translucency. SpLightingOnlyRenderer can draw
# translucent surfaces into the GBuffer as opaque lit surfaces instead, but we set FSpLightingOnlyRenderSettings::TranslucentOpacityThreshold
# to 1.0 above, which discards every translucent pixel, so the surfaces behind them are lit instead (see SpLightingOnlyRenderer::drawTranslucentSurfacesIntoGBuffer_RenderThread(...)).
#

engine_show_flag_settings["sp_lighting_only"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightingOnlyOverride", enabled=True),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Translucency", enabled=False)
]

# sp_lighting_only_diffuse_color == lighting_only_diffuse_color - Materials=False + Translucency=False (see sp_lighting_only)

engine_show_flag_settings["sp_lighting_only_diffuse_color"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientCubemap", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientOcclusion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Atmosphere", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Bloom", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="CameraImperfections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ColorGrading", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DepthOfField", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DistanceFieldAO", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DynamicShadows", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="EyeAdaptation", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Fog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Grain", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HighResScreenshotMask", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HitProxies", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HMDDistortion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="IndirectLightingCache", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LensFlares", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightFunctions", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Lighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightingOnlyOverride", enabled=True),
    unreal.EngineShowFlagsSetting(show_flag_name="LightShafts", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LocalExposure", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenGlobalIllumination", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MegaLights", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MotionBlur", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="OnScreenDebug", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ReflectionEnvironment", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenPercentage", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenSpaceReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SeparateTranslucency", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ShaderPrint", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SkyLighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="StereoRendering", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TexturedLightProfiles", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ToneCurve", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Tonemapper", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Translucency", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Vignette", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VirtualShadowMapPersistentData", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricFog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricLightmap", enabled=False)
]

# sp_proxy_ids == disable_all + Translucency=False

#
# Proxy materials are always opaque, so the only translucent geometry in an SP proxy ID capture is translucent
# show-only meshes and hair cards. Unreal's renderer would draw them with their own lit materials, blending them into
# the proxy IDs behind them, and SpProxyIdRenderer::overwriteSceneColorWithAllShowOnlyComponentProxyIds_RenderThread(...)
# would not overwrite pixels whose opacity is at or below the corresponding opacity threshold. So we disable
# translucency, and SpProxyIdRenderer asserts that it's disabled.
#

engine_show_flag_settings["sp_proxy_ids"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientCubemap", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientOcclusion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Atmosphere", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Bloom", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="CameraImperfections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ColorGrading", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DepthOfField", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DistanceFieldAO", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DynamicShadows", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="EyeAdaptation", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Fog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Grain", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HighResScreenshotMask", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HitProxies", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HMDDistortion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="IndirectLightingCache", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LensFlares", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightFunctions", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Lighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightShafts", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LocalExposure", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenGlobalIllumination", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MegaLights", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MotionBlur", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="OnScreenDebug", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="PostProcessing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="PostProcessMaterial", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ReflectionEnvironment", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenPercentage", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenSpaceReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SeparateTranslucency", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ShaderPrint", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SkyLighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="StereoRendering", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TexturedLightProfiles", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ToneCurve", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Tonemapper", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Translucency", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Vignette", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VirtualShadowMapPersistentData", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricFog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricLightmap", enabled=False)
]

#
# Show flags for multiple components
#

# disable_all

#
# For the disable_all settings, we mimic various locations in the UE source code that turn off show flags, we
# disable various show flags that are visible in the editor:
#
#   - FEngineShowFlags::DisableAdvancedFeatures()
#   - UMoviePipelineObjectIdRenderPass::GetViewShowFlags(...)
#   - General Show Flags, Advanced Show Flags, Light Types Show Flags, Lighting Components Show Flags,
#     Lighting Features Show Flags, Post Processing Show Flags, Hidden Show Flags
#

engine_show_flag_settings["disable_all"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientCubemap", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientOcclusion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Atmosphere", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Bloom", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="CameraImperfections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ColorGrading", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DepthOfField", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DistanceFieldAO", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DynamicShadows", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="EyeAdaptation", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Fog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Grain", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HighResScreenshotMask", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HitProxies", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HMDDistortion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="IndirectLightingCache", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LensFlares", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightFunctions", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Lighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightShafts", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LocalExposure", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenGlobalIllumination", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MegaLights", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MotionBlur", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="OnScreenDebug", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="PostProcessing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="PostProcessMaterial", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ReflectionEnvironment", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenPercentage", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenSpaceReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SeparateTranslucency", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ShaderPrint", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SkyLighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="StereoRendering", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TexturedLightProfiles", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ToneCurve", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Tonemapper", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Vignette", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VirtualShadowMapPersistentData", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricFog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricLightmap", enabled=False)
]

# disable_all_except_post_processing_material

engine_show_flag_settings["disable_all_except_post_processing_material"] = \
[
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientCubemap", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AmbientOcclusion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="AntiAliasing", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Atmosphere", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Bloom", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="CameraImperfections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ColorGrading", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DepthOfField", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DistanceFieldAO", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="DynamicShadows", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="EyeAdaptation", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Fog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Grain", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HighResScreenshotMask", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HitProxies", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="HMDDistortion", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="IndirectLightingCache", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LensFlares", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightFunctions", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Lighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LightShafts", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LocalExposure", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenGlobalIllumination", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="LumenReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MegaLights", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="MotionBlur", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="OnScreenDebug", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ReflectionEnvironment", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenPercentage", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ScreenSpaceReflections", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SeparateTranslucency", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ShaderPrint", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="SkyLighting", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="StereoRendering", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TemporalAA", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="TexturedLightProfiles", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="ToneCurve", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Tonemapper", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="Vignette", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VirtualShadowMapPersistentData", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricFog", enabled=False),
    unreal.EngineShowFlagsSetting(show_flag_name="VolumetricLightmap", enabled=False)
]

#
# Channel data types
#
# We choose each component's channel data type to match the precision of the underlying source, so we never lose
# precision. Components that read Metallic, Specular, Roughness, or AO use UInt8, because the GBuffer stores these
# values as linear 8-bit unorm values (GBS_Metallic, GBS_Specular, GBS_Roughness use GBC_Raw_Unorm_8 in GBufferB, and GBS_GenericAO
# uses GBC_Raw_Unorm_8 in the alpha channel of GBufferC, which is not affected by sRGB). See FetchLegacyGBufferInfo(...)
# in Engine/Source/Runtime/RenderCore/Private/GBufferInfo.cpp. This assumes the default r.GBufferFormat=1; if r.GBufferFormat=5,
# these values are stored as 16-bit floats, and UInt8 would lose precision. BaseColor is also stored as 8-bit unorm, but
# in an sRGB-flagged render target (GBufferC), so it is decoded to linear by the GPU using an implementation-defined
# scheme, and we use Float32 to preserve the decoded values exactly.
#

#
# Resolve to opaque
#
# For components that set use_sp_resolve_to_opaque_rendering, USpSceneCaptureComponent2D resolves translucent surfaces
# and hair strands to opaque before post-process materials read the scene textures that scene_texture identifies, so
# each pixel describes a single surface, see SpResolveToOpaqueRenderer. We set use_sp_resolve_to_opaque_rendering for
# every component that reads scene depth, the GBuffer, or custom stencil, but not for components that read
# PostProcessInput2 (i.e., scene color), which isn't resolved, or for lighting-only and proxy ID components, which can't
# be combined with it.
#

blueprint_desc = \
{
    "blueprint_name": "BP_CameraSensor",
    "blueprint_dir": "/SpContent/Blueprints",
    "component_descs":
    [
        {
            "name": "final_tone_curve_hdr",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.U_INT8,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_TONE_CURVE_HDR,
            "dynamic_global_illumination_method": unreal.DynamicGlobalIlluminationMethod.LUMEN,
            "reflection_method": unreal.ReflectionMethod.LUMEN,
            "lumen_surface_cache_resolution": 1.0,
            "show_flag_settings": engine_show_flag_settings["final_tone_curve_hdr"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA8_SRGB
        },
        {
            "name": "base_color_as_stored_in_gbuffer",
            "width": width*spatial_supersampling_factor,
            "height": height*spatial_supersampling_factor,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.U_INT8, # lossless because the GBuffer stores this value as an 8-bit linear value
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.BASE_COLOR_AS_STORED_IN_G_BUFFER,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA8,
            "texture_render_target_srgb": False,
            "texture_render_target_force_linear_gamma": True,
            "texture_render_target_gamma": 1.0
        },
        {
            "name": "custom_stencil",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 1,
            "channel_data_type": unreal.SpArrayDataType.U_INT8,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.CUSTOM_STENCIL,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_R8
        },
        {
            "name": "diffuse_and_specular_post_process_input_2",
            "width": width*spatial_supersampling_factor,
            "height": height*spatial_supersampling_factor,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT16,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.POST_PROCESS_INPUT2,
            "use_scene_post_process_volumes": False,
            "dynamic_global_illumination_method": unreal.DynamicGlobalIlluminationMethod.LUMEN,
            "reflection_method": unreal.ReflectionMethod.LUMEN,
            "lumen_surface_cache_resolution": 1.0,
            "show_flag_settings": engine_show_flag_settings["diffuse_and_specular"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA16F
        },
        {
            "name": "diffuse_color",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT32,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.DIFFUSE_COLOR,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA32F
        },
        {
            "name": "diffuse_only_post_process_input_2",
            "width": width*spatial_supersampling_factor,
            "height": height*spatial_supersampling_factor,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT16,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.POST_PROCESS_INPUT2,
            "use_scene_post_process_volumes": False,
            "dynamic_global_illumination_method": unreal.DynamicGlobalIlluminationMethod.LUMEN,
            "reflection_method": unreal.ReflectionMethod.LUMEN,
            "lumen_surface_cache_resolution": 1.0,
            "show_flag_settings": engine_show_flag_settings["diffuse_only"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA16F
        },
        {
            "name": "hit_proxy_ids",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.U_INT8,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "show_flag_settings": engine_show_flag_settings["hit_proxy_ids"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA8,
            "texture_render_target_srgb": False,
            "texture_render_target_force_linear_gamma": True,
            "texture_render_target_gamma": 1.0
        },
        {
            "name": "lighting_only_diffuse_color",
            "width": width*spatial_supersampling_factor,
            "height": height*spatial_supersampling_factor,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT32,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.DIFFUSE_COLOR,
            "show_flag_settings": engine_show_flag_settings["lighting_only_diffuse_color"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA32F
        },
        {
            "name": "lighting_only_post_process_input_2",
            "width": width*spatial_supersampling_factor,
            "height": height*spatial_supersampling_factor,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT16,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.POST_PROCESS_INPUT2,
            "use_scene_post_process_volumes": False,
            "dynamic_global_illumination_method": unreal.DynamicGlobalIlluminationMethod.LUMEN,
            "reflection_method": unreal.ReflectionMethod.LUMEN,
            "lumen_surface_cache_resolution": 1.0,
            "show_flag_settings": engine_show_flag_settings["lighting_only"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA16F
        },
        {
            "name": "material_ao",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 1,
            "channel_data_type": unreal.SpArrayDataType.U_INT8, # lossless because the GBuffer stores this value as an 8-bit linear value
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.MATERIAL_AO,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_R8
        },
        {
            "name": "metallic",
            "width": width*spatial_supersampling_factor,
            "height": height*spatial_supersampling_factor,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 1,
            "channel_data_type": unreal.SpArrayDataType.U_INT8, # lossless because the GBuffer stores this value as an 8-bit linear value
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.METALLIC,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_R8
        },
        {
            "name": "roughness",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 1,
            "channel_data_type": unreal.SpArrayDataType.U_INT8, # lossless because the GBuffer stores this value as an 8-bit linear value
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.ROUGHNESS,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_R8
        },
        {
            "name": "scene_depth",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 1,
            "channel_data_type": unreal.SpArrayDataType.FLOAT32,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.SCENE_DEPTH,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_R32F
        },
        {
            "name": "sp_depth_meters",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 1,
            "channel_data_type": unreal.SpArrayDataType.FLOAT32,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.SP_DEPTH_METERS,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_R32F
        },
        {
            "name": "sp_lighting_only_diffuse_color",
            "width": width*spatial_supersampling_factor,
            "height": height*spatial_supersampling_factor,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT32,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.DIFFUSE_COLOR,
            "use_sp_lighting_only_rendering": True,
            "lighting_only_render_settings": sp_lighting_only_render_settings,
            "show_flag_settings": engine_show_flag_settings["sp_lighting_only_diffuse_color"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA32F
        },
        {
            "name": "sp_lighting_only_post_process_input_2",
            "width": width*spatial_supersampling_factor,
            "height": height*spatial_supersampling_factor,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT16,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.POST_PROCESS_INPUT2,
            "use_sp_lighting_only_rendering": True,
            "lighting_only_render_settings": sp_lighting_only_render_settings,
            "use_scene_post_process_volumes": False,
            "dynamic_global_illumination_method": unreal.DynamicGlobalIlluminationMethod.LUMEN,
            "reflection_method": unreal.ReflectionMethod.LUMEN,
            "lumen_surface_cache_resolution": 1.0,
            "show_flag_settings": engine_show_flag_settings["sp_lighting_only"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA16F
        },
        {
            "name": "sp_proxy_ids_float16",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT16,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "show_flag_settings": engine_show_flag_settings["sp_proxy_ids"],
            "proxy_mesh_component_manager_class": unreal.SpProxyIdsComponentManager,
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA16F
        },
        {
            "name": "sp_proxy_ids_uint8",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.U_INT8,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "show_flag_settings": engine_show_flag_settings["sp_proxy_ids"],
            "proxy_mesh_component_manager_class": unreal.SpProxyIdsComponentManager,
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA8,
            "texture_render_target_srgb": False,
            "texture_render_target_force_linear_gamma": True,
            "texture_render_target_gamma": 1.0
        },
        {
            "name": "sp_unlit_float16",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT16,
            "capture_source": unreal.SceneCaptureSource.SCS_SCENE_COLOR_HDR, # needed to access negative values when there is no post-processing material
            "show_flag_settings": engine_show_flag_settings["disable_all"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA16F
        },
        {
            "name": "sp_unlit_uint8",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.U_INT8,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "show_flag_settings": engine_show_flag_settings["disable_all"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA8,
            "texture_render_target_srgb": False,
            "texture_render_target_force_linear_gamma": True,
            "texture_render_target_gamma": 1.0
        },
        {
            "name": "sp_view_normal",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT32,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.SP_VIEW_NORMAL,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA32F
        },
        {
            "name": "sp_world_position",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT32,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.SP_WORLD_POSITION,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA32F
        },
        {
            "name": "specular_for_lighting",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 1,
            "channel_data_type": unreal.SpArrayDataType.U_INT8, # lossless because the GBuffer stores this value as an 8-bit linear value
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.SPECULAR_FOR_LIGHTING,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_R8
        },
        {
            "name": "world_normal",
            "width": width,
            "height": height,
            "fov_angle": fov_angle,
            "num_channels_per_pixel": 4,
            "channel_data_type": unreal.SpArrayDataType.FLOAT16,
            "capture_source": unreal.SceneCaptureSource.SCS_FINAL_COLOR_HDR,
            "scene_texture": unreal.SpSceneTexture.WORLD_NORMAL,
            "use_sp_resolve_to_opaque_rendering": True,
            "show_flag_settings": engine_show_flag_settings["disable_all_except_post_processing_material"],
            "texture_render_target_format": unreal.TextureRenderTargetFormat.RTF_RGBA16F
        }
    ]
}

asset_registry = unreal.AssetRegistryHelpers.get_asset_registry()
editor_asset_subsystem = unreal.get_editor_subsystem(unreal.EditorAssetSubsystem)


if __name__ == "__main__":

    # Explicitly load "/SpContent" into the asset registry, since it won't be loaded by default if we are
    # running as a commandlet, i.e., when the editor is invoked from the command-line with -run=pythonscript
    # as opposed to -ExecutePythonScript.
    asset_registry.scan_paths_synchronous(paths=["/SpContent"])

    # remove existing blueprint
    blueprint_path = posixpath.join(blueprint_desc["blueprint_dir"], blueprint_desc["blueprint_name"])
    if unreal.EditorAssetLibrary.does_asset_exist(asset_path=blueprint_path):
        spear.log("Asset exists, removing: ", blueprint_path)
        success = unreal.EditorAssetLibrary.delete_asset(asset_path_to_delete=blueprint_path)
        assert success

    # create blueprint
    spear.log("Creating blueprint: ", blueprint_path)
    blueprint_asset = spear.editor.create_blueprint_asset(
        asset_name=blueprint_desc["blueprint_name"],
        package_dir=blueprint_desc["blueprint_dir"],
        parent_class=unreal.Actor)

    blueprint_subobject_descs = spear.editor.get_subobject_descs_for_blueprint_asset(blueprint_asset=blueprint_asset)
    assert len(blueprint_subobject_descs) == 2
    assert isinstance(blueprint_subobject_descs[0]["object"], unreal.Actor)          # the 0th entry always refers to the actor itself
    assert isinstance(blueprint_subobject_descs[1]["object"], unreal.SceneComponent) # the 1st entry must be the root component in this case because there are only 2 entries

    # create SpStableNameComponent
    component_name = "sp_stable_name_component"
    spear.log("Creating component: ", component_name)
    parent_data_handle = blueprint_subobject_descs[0]["data_handle"] # actor
    sp_stable_name_component_desc = spear.editor.add_new_subobject_to_blueprint_asset(
        blueprint_asset=blueprint_asset,
        parent_data_handle=parent_data_handle,
        subobject_name=component_name,
        subobject_class=unreal.SpStableNameComponent)

    # create SpSceneCaptureComponent2Ds
    for component_desc in blueprint_desc["component_descs"]:

        spear.log("Creating component: ", component_desc["name"])
        parent_data_handle = blueprint_subobject_descs[1]["data_handle"] # root component
        sp_scene_capture_component_2d_desc = spear.editor.add_new_subobject_to_blueprint_asset(
            blueprint_asset=blueprint_asset,
            parent_data_handle=parent_data_handle,
            subobject_name=component_desc["name"],
            subobject_class=unreal.SpSceneCaptureComponent2D)

        sp_scene_capture_component_2d = sp_scene_capture_component_2d_desc["object"]

        # SpSceneCaptureComponent2D properties (required)

        sp_scene_capture_component_2d.set_editor_property(name="width", value=component_desc["width"])
        sp_scene_capture_component_2d.set_editor_property(name="height", value=component_desc["height"])
        sp_scene_capture_component_2d.set_editor_property(name="num_channels_per_pixel", value=component_desc["num_channels_per_pixel"])
        sp_scene_capture_component_2d.set_editor_property(name="channel_data_type", value=component_desc["channel_data_type"])
        sp_scene_capture_component_2d.set_editor_property(name="capture_source", value=component_desc["capture_source"])

        # SpSceneCaptureComponent2D properties (optional)

        if "scene_texture" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="scene_texture", value=component_desc["scene_texture"])

        if "proxy_mesh_component_manager_class" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="proxy_mesh_component_manager_class", value=component_desc["proxy_mesh_component_manager_class"])

        if "use_sp_lighting_only_rendering" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="use_sp_lighting_only_rendering", value=component_desc["use_sp_lighting_only_rendering"])

        if "lighting_only_render_settings" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="lighting_only_render_settings", value=component_desc["lighting_only_render_settings"])

        if "use_sp_resolve_to_opaque_rendering" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="use_sp_resolve_to_opaque_rendering", value=component_desc["use_sp_resolve_to_opaque_rendering"])

        if "use_scene_post_process_volumes" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="use_scene_post_process_volumes", value=component_desc["use_scene_post_process_volumes"])

        if "texture_render_target_format" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="override_texture_render_target_format", value=True)
            sp_scene_capture_component_2d.set_editor_property(name="texture_render_target_format", value=component_desc["texture_render_target_format"])

        if "texture_render_target_srgb" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="override_texture_render_target_srgb", value=True)
            sp_scene_capture_component_2d.set_editor_property(name="texture_render_target_srgb", value=component_desc["texture_render_target_srgb"])

        if "texture_render_target_force_linear_gamma" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="override_texture_render_target_force_linear_gamma", value=True)
            sp_scene_capture_component_2d.set_editor_property(name="texture_render_target_force_linear_gamma", value=component_desc["texture_render_target_force_linear_gamma"])

        if "texture_render_target_gamma" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="override_texture_render_target_gamma", value=True)
            sp_scene_capture_component_2d.set_editor_property(name="texture_render_target_gamma", value=component_desc["texture_render_target_gamma"])

        # SceneCaptureComponent2D properties (optional)

        if "fov_angle" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="fov_angle", value=component_desc["fov_angle"])

        # SceneCaptureComponent properties (optional)

        if "show_flag_settings" in component_desc:
            sp_scene_capture_component_2d.set_editor_property(name="show_flag_settings", value=component_desc["show_flag_settings"])

        # PostProcessingSettings properties (optional)

        if "dynamic_global_illumination_method" in component_desc:
            post_process_settings = sp_scene_capture_component_2d.get_editor_property(name="post_process_settings") # returns a reference, so edits persist on the parent
            post_process_settings.set_editor_property(name="override_dynamic_global_illumination_method", value=True)
            post_process_settings.set_editor_property(name="dynamic_global_illumination_method", value=component_desc["dynamic_global_illumination_method"])

        if "reflection_method" in component_desc:
            post_process_settings = sp_scene_capture_component_2d.get_editor_property(name="post_process_settings") # returns a reference, so edits persist on the parent
            post_process_settings.set_editor_property(name="override_reflection_method", value=True)
            post_process_settings.set_editor_property(name="reflection_method", value=component_desc["reflection_method"])

        if "lumen_surface_cache_resolution" in component_desc:
            post_process_settings = sp_scene_capture_component_2d.get_editor_property(name="post_process_settings") # returns a reference, so edits persist on the parent
            post_process_settings.set_editor_property(name="override_lumen_surface_cache_resolution", value=True)
            post_process_settings.set_editor_property(name="lumen_surface_cache_resolution", value=component_desc["lumen_surface_cache_resolution"])

    # compile blueprint
    unreal.BlueprintEditorLibrary.compile_blueprint(blueprint=blueprint_asset)

    # save blueprint
    spear.log("Saving blueprint: ", blueprint_path)
    editor_asset_subsystem.save_loaded_asset(asset_to_save=blueprint_asset)

    spear.log("Done.")
