#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

# Before running this file, rename user_config.yaml.example -> user_config.yaml and modify it with appropriate paths for your system.

import argparse
import colorsys
import numpy as np
import os
import pandas as pd
import PIL.Image
import re
import shutil
import spear


parser = argparse.ArgumentParser()
parser.add_argument("--teaser", action="store_true")
args = parser.parse_args()

if args.teaser:
    width = 1920
    height = 1080
else:
    width = None
    height = None

np.random.seed(0)

M_hypersim_camera_from_unreal_camera = np.array([[  0, 1, 0],
                                                 [  0, 0, 1],
                                                 [ -1, 0, 0]], dtype=np.float32)

# foreground_actor_name = "Meshes/05_chair/LivingRoom_Chair_02"
# foreground_actor_name = "Meshes/40_otherprop/Vase_03"
foreground_actor_name = "Meshes/35_lamp/Ceiling_LivingRoom_Lights"

semantic_instance_categories = [
    # "Meshes/01_wall",
    # "Meshes/02_floor",
    "Meshes/03_cabinet",
    "Meshes/05_chair",
    "Meshes/06_sofa",
    "Meshes/07_table",
    "Meshes/08_door",
    "Meshes/09_window",
    "Meshes/10_bookshelf",
    "Meshes/11_picture",
    "Meshes/16_curtain",
    "Meshes/18_pillow",
    "Meshes/19_mirror",
    "Meshes/20_floormat",
    # "Meshes/22_ceiling",
    "Meshes/34_sink",
    "Meshes/35_lamp",
    "Meshes/38_otherstructure",
    "Meshes/40_otherprop"]

hair_coverage_threshold = 0.0
translucent_opacity_threshold = 1.0

component_descs = \
[
    {
        "name": "final_tone_curve_hdr",
        "spatial_supersampling_factor": 1,
        "read_primary_pixel_data": True,
        "user_scene_texture_names": [],
        "visualize_funcs":
        {
            "data": lambda data : data
        }
    },
    {
        "name": "diffuse_and_specular",
        "spatial_supersampling_factor": 2,
        "read_primary_pixel_data": False,
        "user_scene_texture_names": ["PostProcessInput2"],
        "visualize_funcs":
        {
            "PostProcessInput2": lambda data : data
        }
    },
    {
        "name": "diffuse_only",
        "spatial_supersampling_factor": 2,
        "read_primary_pixel_data": False,
        "user_scene_texture_names": ["PostProcessInput2"],
        "visualize_funcs":
        {
            "PostProcessInput2": lambda data : data
        }
    },
    {
        "name": "hit_proxy_ids",
        "spatial_supersampling_factor": 1,
        "read_primary_pixel_data": True,
        "user_scene_texture_names": [],
        "visualize_funcs":
        {
            "data": lambda data : data
        }
    },
    {
        "name": "lighting_only",
        "spatial_supersampling_factor": 2,
        "read_primary_pixel_data": False,
        "user_scene_texture_names": ["DiffuseColor", "PostProcessInput2"],
        "visualize_funcs":
        {
            "DiffuseColor":      lambda data : data,
            "PostProcessInput2": lambda data : data
        }
    },
    {
        "name": "sp_lighting_only",
        "spatial_supersampling_factor": 2,
        "read_primary_pixel_data": False,
        "user_scene_texture_names": ["DiffuseColor", "PostProcessInput2"],
        "visualize_funcs":
        {
            "DiffuseColor":      lambda data : data,
            "PostProcessInput2": lambda data : data
        }
    },
    {
        "name": "sp_proxy_ids_uint8",
        "spatial_supersampling_factor": 1,
        "read_primary_pixel_data": True,
        "user_scene_texture_names": [],
        "proxy_id_hair_coverage_threshold": hair_coverage_threshold,
        "proxy_id_translucent_opacity_threshold": translucent_opacity_threshold,
        "visualize_funcs":
        {
            "data": lambda data : data
        }
    },
    {
        "name": "sp_ust_only_0",
        "spatial_supersampling_factor": 1,
        "read_primary_pixel_data": False,
        "user_scene_texture_names": ["MaterialAO", "Roughness", "SpecularForLighting", "SpDepthMeters", "SpWorldPosition", "WorldNormal"],
        "resolve_to_opaque_hair_coverage_threshold": hair_coverage_threshold,
        "resolve_to_opaque_translucent_opacity_threshold": translucent_opacity_threshold,
        "visualize_funcs":
        {
            "MaterialAO":          lambda data : data[:,:,[0,0,0]],
            "Roughness":           lambda data : data[:,:,[0,0,0]],
            "SpecularForLighting": lambda data : data[:,:,[0,0,0]],
            "SpDepthMeters":       lambda data : spear.image.normalize(data=data[:,:,0], min=0.0, max=7.5),
            "SpWorldPosition":     lambda data : spear.image.normalize(data=data, min=-100.0, max=100.0),
            "WorldNormal":         lambda data : spear.image.normalize(data=data[:,:,[0,1,2]], min=-1.0, max=1.0)
        }
    },
    {
        "name": "sp_ust_only_1",
        "spatial_supersampling_factor": 2,
        "read_primary_pixel_data": False,
        "user_scene_texture_names": ["BaseColorAsStoredInGBuffer", "Metallic"],
        "resolve_to_opaque_hair_coverage_threshold": hair_coverage_threshold,
        "resolve_to_opaque_translucent_opacity_threshold": translucent_opacity_threshold,
        "visualize_funcs":
        {
            "BaseColorAsStoredInGBuffer": lambda data : data,
            "Metallic":                   lambda data : data[:,:,[0,0,0]],
        }
    }
]


if __name__ == "__main__":

    # create output dir
    images_dir = spear.path.realpath(os.path.dirname(__file__), "images")
    if os.path.exists(images_dir):
        spear.log("Directory exists, removing: ", images_dir)
        shutil.rmtree(images_dir, ignore_errors=True)
    os.makedirs(images_dir, exist_ok=True)

    # create instance
    config = spear.get_config(user_config_files=[spear.path.realpath(os.path.dirname(__file__), "user_config.yaml")])
    spear.configure_system(config=config)
    instance = spear.Instance(config=config)
    game = instance.get_game()

    # hit proxies are only available in the editor (including PIE)
    running_in_editor = instance.engine_globals_service.is_editor()
    if not running_in_editor:
        spear.log("Not running in the editor, skipping hit proxy image...")
        component_descs = [ desc for desc in component_descs if desc["name"] != "hit_proxy_ids" ]

    # initialize actors and components
    with instance.begin_frame():

        # force high-res textures for captured images
        game.console_service.set_cvar(name="r.Streaming.FramesForFullUpdate", value=0)
        game.console_service.set_cvar(name="r.Streaming.FullyLoadUsedTextures", value=1)

        # # force Cinematic rendering quality levels for captured images (except use Epic quality for GI otherwise Lumen's internally allocated textures might be too big depending on viewport size)
        # previous_quality_levels = game.cdo.USpScalability.GetQualityLevels()
        # cinematic_quality_levels = game.cdo.USpQualityLevelsUtils.QualityLevelsFromSingleQualityLevel(QualityLevel="Cinematic")
        # cinematic_quality_levels_epic_gi = game.cdo.USpQualityLevelsUtils.SetGlobalIlluminationQuality(QualityLevels=cinematic_quality_levels, QualityLevel="Epic", as_dict=True)["QualityLevels"]
        # game.rendering_quality_service.log_quality_levels(label="Previous quality levels:", quality_levels=previous_quality_levels)
        # game.rendering_quality_service.log_quality_levels(label="New quality levels:", quality_levels=cinematic_quality_levels_epic_gi)
        # game.cdo.USpScalability.SetQualityLevels(QualityLevels=cinematic_quality_levels_epic_gi)

        # # we set cinematic_quality_settings=False because we already do our own customization above
        # game.rendering_quality_service.set_default_mrq_rendering_quality(cinematic_quality_settings=False)

        # alternatively we can just set default MRQ quality because game.viewport_service.align_camera_with_viewport() will limit the size of our camera components if they're too big
        game.rendering_quality_service.set_default_mrq_rendering_quality()

        # initialize segmentation service
        game.segmentation_service.initialize()

        # spawn camera sensor
        bp_camera_sensor_uclass = game.unreal_service.load_class(uclass="AActor", name="/SpContent/Blueprints/BP_CameraSensor_UST.BP_CameraSensor_UST_C")
        bp_camera_sensor = game.unreal_service.spawn_actor(uclass=bp_camera_sensor_uclass)

        # get camera components

        final_tone_curve_hdr_component = None

        for component_desc in component_descs:
            component_desc["component"] = game.unreal_service.get_component_by_name(actor=bp_camera_sensor, component_name=f"DefaultSceneRoot.{component_desc['name']}", uclass="USpSceneCaptureComponent2D")

            # get final_tone_curve_hdr_component
            if component_desc["name"] == "final_tone_curve_hdr":
                final_tone_curve_hdr_component = component_desc["component"]

        assert final_tone_curve_hdr_component is not None

        # configure components to match the viewport (width, height, FOV, etc)

        viewport_desc = game.viewport_service.get_current_viewport_desc()
        R_world_from_camera = spear.math.to_numpy_matrix_from_spear_rotator(spear_rotator=viewport_desc["camera_rotation"], as_matrix=True)
        R_camera_from_world = R_world_from_camera.T.A
        w = width if width is not None else viewport_desc["viewport_size_x"]
        h = height if height is not None else viewport_desc["viewport_size_y"]
        components = [ desc["component"] for desc in component_descs ]
        widths = [ w*desc["spatial_supersampling_factor"] for desc in component_descs ]
        heights = [ h*desc["spatial_supersampling_factor"] for desc in component_descs ]

        game.viewport_service.align_camera_with_viewport(camera_sensor=bp_camera_sensor, camera_components=components, viewport_desc=viewport_desc, widths=widths, heights=heights)

        # need to call Initialize() after calling game.segmentation_service.initialize()
        # need to call initialize_sp_funcs() after calling Initialize() because read_pixels() is registered during Initialize()
        for component_desc in component_descs:
            component_desc["component"].UserSceneTextureNames = component_desc["user_scene_texture_names"]
            component_desc["component"].bReadPrimaryPixelData = component_desc["read_primary_pixel_data"]

            if "resolve_to_opaque_hair_coverage_threshold" in component_desc:
                assert component_desc["component"].bUseSpResolveToOpaqueRendering.get()
                component_desc["component"].ResolveToOpaqueRenderSettings.HairCoverageThreshold = component_desc["resolve_to_opaque_hair_coverage_threshold"]

            if "resolve_to_opaque_translucent_opacity_threshold" in component_desc:
                assert component_desc["component"].bUseSpResolveToOpaqueRendering.get()
                component_desc["component"].ResolveToOpaqueRenderSettings.TranslucentOpacityThreshold = component_desc["resolve_to_opaque_translucent_opacity_threshold"]

            if "proxy_id_hair_coverage_threshold" in component_desc:
                assert component_desc["component"].ProxyMeshComponentManagerClass.get()
                component_desc["component"].ProxyIdRenderSettings.HairCoverageThreshold = component_desc["proxy_id_hair_coverage_threshold"]

            if "proxy_id_translucent_opacity_threshold" in component_desc:
                assert component_desc["component"].ProxyMeshComponentManagerClass.get()
                component_desc["component"].ProxyIdRenderSettings.TranslucentOpacityThreshold = component_desc["proxy_id_translucent_opacity_threshold"]

            component_desc["component"].Initialize()
            component_desc["component"].initialize_sp_funcs()

    with instance.end_frame():
        pass # we could get rendered data here, but the rendered image will look better if we let temporal anti-aliasing etc accumulate additional information across frames

    # waits for the engine to be completely idle, advances a minimum of 4 frames, necessary after game.segmentation_service.initialize()
    game.async_loading_service.wait_for_engine_idle()

    # get rendered frame
    with instance.begin_frame():
        pass
    with instance.end_frame():
        for component_desc in component_descs:
            data_bundle = component_desc["component"].read_pixels()
            component_desc["arrays"] = data_bundle["arrays"]

        # create component desc map for easier bookkeeping later
        component_desc_map = { desc["name"]: desc for desc in component_descs }

        sp_proxy_ids_bgra_uint8_image = component_desc_map["sp_proxy_ids_uint8"]["arrays"]["data"]
        segmentation_data = game.segmentation_service.get_segmentation_data(sp_proxy_ids_bgra_uint8_image=sp_proxy_ids_bgra_uint8_image)
        proxy_id_image = segmentation_data["id_image"]
        proxy_id_descs = segmentation_data["id_descs"]

        # hit proxy IDs are only valid until render state is recreated, so we get hit proxy descs in the same frame that we read pixels
        if running_in_editor:
            hit_proxy_ids_bgra_uint8_image = component_desc_map["hit_proxy_ids"]["arrays"]["data"]
            hit_proxy_segmentation_data = game.hit_proxy_service.get_segmentation_data(hit_proxy_ids_bgra_uint8_image=hit_proxy_ids_bgra_uint8_image)
            hit_proxy_id_image = hit_proxy_segmentation_data["id_image"]
            hit_proxy_id_descs = hit_proxy_segmentation_data["id_descs"]

    # get actor names and pointers
    actor_names = [ proxy_id_desc["ActorStableName"] for proxy_id_desc in proxy_id_descs ]
    actor_ptrs = [ proxy_id_desc["Actor"].ptr for proxy_id_desc in proxy_id_descs ]
    assert actor_names[0] == ""
    assert actor_ptrs[0] == 0

    # get material pointers
    material_ptrs = [ proxy_id_desc["Material"].ptr for proxy_id_desc in proxy_id_descs ]
    assert material_ptrs[0] == 0

    # get unique actors
    unique_actor_ptrs, unique_actor_ptrs_index, unique_actor_ptrs_inverse = np.unique(actor_ptrs, return_index=True, return_inverse=True)
    unique_actor_names = [ actor_names[i] for i in unique_actor_ptrs_index ]

    # load semantic label descs from CSV
    df = pd.read_csv(spear.path.realpath(os.path.dirname(__file__), "semantic_label_descs.csv"), comment="#")
    df.columns = df.columns.str.strip()
    csv_semantic_ids = df["semantic_id"].to_numpy()

    # get per-unique-actor semantic IDs, actors whose names don't match a semantic ID in the CSV are assigned 0
    unique_actor_semantic_ids = np.array([ 0 if not re.search(r"Meshes/(\d+)_", name) else int(re.search(r"Meshes/(\d+)_", name).group(1)) for name in unique_actor_names ])
    unique_actor_semantic_ids[np.logical_not(np.isin(unique_actor_semantic_ids, csv_semantic_ids))] = 0
    semantic_id_image = unique_actor_semantic_ids[unique_actor_ptrs_inverse[proxy_id_image]]

    # get per-unique-actor semantic instance IDs
    unique_actor_is_semantic_instance = np.array([ any([ name.startswith(category) for category in semantic_instance_categories ]) for name in unique_actor_names ])
    num_semantic_instances = np.count_nonzero(unique_actor_is_semantic_instance) + 1
    unique_actor_semantic_instance_ids = np.zeros(len(unique_actor_ptrs), dtype=np.uint32)
    unique_actor_semantic_instance_ids[unique_actor_is_semantic_instance] = np.arange(1, num_semantic_instances)
    semantic_instance_id_image = unique_actor_semantic_instance_ids[unique_actor_ptrs_inverse[proxy_id_image]]

    # get unique materials
    unique_material_ptrs, unique_material_ptrs_inverse = np.unique(material_ptrs, return_inverse=True)
    num_materials = len(unique_material_ptrs)
    material_id_image = unique_material_ptrs_inverse[proxy_id_image]

    # get foreground actor
    foreground_actor_proxy_ids = np.where([ foreground_actor_name == actor_name for actor_name in actor_names])[0]
    spear.log("foreground_actor_proxy_ids: ", foreground_actor_proxy_ids)
    spear.log("foreground_actor_proxy_descs:")
    for proxy_id in foreground_actor_proxy_ids:
        spear.pprint(obj=proxy_id_descs[proxy_id], depth=1)

    # get colors for semantic IDs from CSV
    semantic_colors = np.zeros((np.max(csv_semantic_ids) + 1, 3), dtype=np.uint8)
    semantic_colors[csv_semantic_ids] = df[["semantic_color_r", "semantic_color_g", "semantic_color_b"]].to_numpy()

    # generate colors for semantic instance IDs
    semantic_instance_colors = np.zeros((num_semantic_instances, 3), dtype=np.uint8)
    for i in range(1, num_semantic_instances):
        semantic_instance_colors[i] = np.round(np.array(colorsys.hsv_to_rgb(np.random.uniform(), 0.8, 1.0))*255.0).astype(np.uint8)

    # generate colors for unique materials
    material_colors = np.zeros((num_materials, 3), dtype=np.uint8)
    for i in range(1, num_materials):
        material_colors[i] = np.round(np.array(colorsys.hsv_to_rgb(np.random.uniform(), 0.8, 1.0))*255.0).astype(np.uint8)

    # generate colors for sp proxy IDs
    sp_proxy_id_colors = np.zeros((len(proxy_id_descs), 3), dtype=np.uint8)
    for i in range(1, len(proxy_id_descs)):
        sp_proxy_id_colors[i] = np.round(np.array(colorsys.hsv_to_rgb(np.random.uniform(), 0.8, 1.0))*255.0).astype(np.uint8)

    # save an image for each component using the component's visualizer function
    for component_desc in component_descs:
        for name, data in component_desc["arrays"].items():
            image_file = spear.path.realpath(images_dir, f"{component_desc['name']}.{name}.png")
            spear.image.save_image(image=component_desc["visualize_funcs"][name](data=data), image_file=image_file)

    # sp proxy id
    sp_proxy_id_colored = sp_proxy_id_colors[proxy_id_image]
    image_file = spear.path.realpath(images_dir, "_sp_proxy_id.png")
    spear.image.save_image(image=sp_proxy_id_colored[:,:,[2,1,0]], image_file=image_file) # RGB -> BGR

    # hit proxy id
    if running_in_editor:
        hit_proxy_id_colors = np.zeros((len(hit_proxy_id_descs), 3), dtype=np.uint8)
        for i in range(1, len(hit_proxy_id_descs)):
            hit_proxy_id_colors[i] = np.round(np.array(colorsys.hsv_to_rgb(np.random.uniform(), 0.8, 1.0))*255.0).astype(np.uint8)
        hit_proxy_id_colored = hit_proxy_id_colors[hit_proxy_id_image]
        image_file = spear.path.realpath(images_dir, "_hit_proxy_id.png")
        spear.image.save_image(image=hit_proxy_id_colored[:,:,[2,1,0]], image_file=image_file) # RGB -> BGR

    # foreground
    if len(foreground_actor_proxy_ids) > 0:
        foreground = np.isin(proxy_id_image, foreground_actor_proxy_ids).astype(np.uint8)*255
        image_file = spear.path.realpath(images_dir, "_foreground.png")
        spear.image.save_image(image=foreground, image_file=image_file)
    else:
        spear.log(f"Foreground actor not found, skipping foreground image: {foreground_actor_name}")

    # semantic
    if np.count_nonzero(unique_actor_semantic_ids) > 0:
        semantic = semantic_colors[semantic_id_image]
        image_file = spear.path.realpath(images_dir, "_semantic.png")
        spear.image.save_image(image=semantic[:,:,[2,1,0]], image_file=image_file) # RGB -> BGR
    else:
        spear.log("No actors with semantic IDs found, skipping semantic image...")

    # semantic instance
    if np.count_nonzero(unique_actor_is_semantic_instance) > 0:
        semantic_instance = semantic_instance_colors[semantic_instance_id_image]
        image_file = spear.path.realpath(images_dir, "_semantic_instance.png")
        spear.image.save_image(image=semantic_instance[:,:,[2,1,0]], image_file=image_file) # RGB -> BGR
    else:
        spear.log("No actors in semantic instance categories found, skipping semantic instance image...")

    # material
    material = material_colors[material_id_image]
    image_file = spear.path.realpath(images_dir, "_material.png")
    spear.image.save_image(image=material[:,:,[2,1,0]], image_file=image_file) # RGB -> BGR

    # camera_normal
    world_normal = component_desc_map["sp_ust_only_0"]["arrays"]["WorldNormal"][:,:,[0,1,2]].astype(np.float32)
    camera_normal = world_normal @ R_camera_from_world.T @ M_hypersim_camera_from_unreal_camera.T # rotate world-space normals into Hypersim camera space
    image_file = spear.path.realpath(images_dir, "_camera_normal.png")
    spear.image.save_image(image=spear.image.normalize(data=camera_normal, min=-1.0, max=1.0), image_file=image_file)

    # diffuse_reflectance
    gamma = 1.0/2.2
    spatial_supersampling_factor = component_desc_map["sp_ust_only_1"]["spatial_supersampling_factor"]
    # We compute diffuse reflectance from the stored base color rather than reading the DiffuseColor scene texture,
    # because UE sets the DiffuseColor of materials that use a subsurface profile (e.g., skin) to approximately 1, and
    # applies the base color in a later subsurface pass (see AdjustBaseColorAndSpecularColorForSubsurfaceProfileLighting(...)
    # in Engine/Shaders/Private/DeferredShadingCommon.ush).
    base_color = component_desc_map["sp_ust_only_1"]["arrays"]["BaseColorAsStoredInGBuffer"][:,:,[0,1,2]].astype(np.float32)
    metallic = component_desc_map["sp_ust_only_1"]["arrays"]["Metallic"][:,:,[0]].astype(np.float32)
    diffuse_reflectance = base_color*(1.0 - metallic)
    diffuse_reflectance = np.power(np.maximum(diffuse_reflectance, 0), gamma)
    diffuse_reflectance = np.clip(diffuse_reflectance, 0.0, 1.0)
    diffuse_reflectance = PIL.Image.fromarray((diffuse_reflectance*255.0).astype(np.uint8))
    diffuse_reflectance = diffuse_reflectance.resize((diffuse_reflectance.width // spatial_supersampling_factor, diffuse_reflectance.height // spatial_supersampling_factor), resample=PIL.Image.Resampling.LANCZOS)
    diffuse_reflectance = np.asarray(diffuse_reflectance).astype(np.float32)/255.0
    image_file = spear.path.realpath(images_dir, "_diffuse_reflectance.png")
    spear.image.save_image(image=diffuse_reflectance, image_file=image_file)

    # diffuse_illumination and diffuse_illumination_sp
    #
    # Unlike for diffuse_reflectance above, reading the DiffuseColor scene texture is correct here, because both
    # components enable the LightingOnlyOverride show flag, which replaces the diffuse color of all lit materials with
    # the same constant. So dividing by DiffuseColor recovers diffuse illumination. The lighting_only component matches
    # the editor's Lighting Only view mode, which replaces all lit opaque and masked materials with an opaque default
    # lit material, so masked materials render as plain unmasked geometry. The sp_lighting_only component uses
    # SpLightingOnlyRenderer, which keeps opacity masks, and draws translucent surfaces as opaque lit surfaces (see
    # editor/create_asset_bp_camera_sensor_ust.py). We get scale and gamma from tone-mapping diffuse_illumination and
    # use them for both images, so the images can be compared directly.
    tone_map_scale = None
    tone_map_gamma = None
    for component_name, image_name in [("lighting_only", "_diffuse_illumination"), ("sp_lighting_only", "_diffuse_illumination_sp")]:
        spatial_supersampling_factor = component_desc_map[component_name]["spatial_supersampling_factor"]
        diffuse_color = component_desc_map[component_name]["arrays"]["DiffuseColor"][:,:,[0,1,2]].astype(np.float32)
        post_process_input_2 = component_desc_map[component_name]["arrays"]["PostProcessInput2"][:,:,[0,1,2]].astype(np.float32)
        diffuse_illumination = post_process_input_2/diffuse_color
        if tone_map_scale is None:
            mask = proxy_id_image != 0
            mask = np.repeat(np.repeat(mask, spatial_supersampling_factor, axis=0), spatial_supersampling_factor, axis=1)
            tone_map_result_dict = spear.image.tone_map_hypersim(image=diffuse_illumination, mask=mask, as_dict=True)
            diffuse_illumination, tone_map_scale, tone_map_gamma = tone_map_result_dict["image_tone_map"], tone_map_result_dict["scale"], tone_map_result_dict["gamma"]
        else:
            diffuse_illumination = np.power(np.maximum(tone_map_scale*diffuse_illumination, 0.0), tone_map_gamma) # use previous scale and gamma
        diffuse_illumination = np.clip(diffuse_illumination, 0.0, 1.0)
        diffuse_illumination = PIL.Image.fromarray((diffuse_illumination*255.0).astype(np.uint8))
        diffuse_illumination = diffuse_illumination.resize((diffuse_illumination.width // spatial_supersampling_factor, diffuse_illumination.height // spatial_supersampling_factor), resample=PIL.Image.Resampling.LANCZOS)
        diffuse_illumination = np.asarray(diffuse_illumination).astype(np.float32)/255.0
        image_file = spear.path.realpath(images_dir, f"{image_name}.png")
        spear.image.save_image(image=diffuse_illumination, image_file=image_file)

    # diffuse_and_specular
    spatial_supersampling_factor = component_desc_map["diffuse_and_specular"]["spatial_supersampling_factor"]
    mask = proxy_id_image != 0
    mask = np.repeat(np.repeat(mask, spatial_supersampling_factor, axis=0), spatial_supersampling_factor, axis=1)
    diffuse_and_specular = component_desc_map["diffuse_and_specular"]["arrays"]["PostProcessInput2"][:,:,[0,1,2]].astype(np.float32)
    tone_map_result_dict = spear.image.tone_map_hypersim(image=diffuse_and_specular, mask=mask, as_dict=True) # get scale and gamma from tone-mapping diffuse_and_specular and use repeatedly
    diffuse_and_specular, tone_map_scale, tone_map_gamma = tone_map_result_dict["image_tone_map"], tone_map_result_dict["scale"], tone_map_result_dict["gamma"]
    diffuse_and_specular = np.clip(diffuse_and_specular, 0.0, 1.0)
    diffuse_and_specular = PIL.Image.fromarray((diffuse_and_specular*255.0).astype(np.uint8))
    diffuse_and_specular = diffuse_and_specular.resize((diffuse_and_specular.width // spatial_supersampling_factor, diffuse_and_specular.height // spatial_supersampling_factor), resample=PIL.Image.Resampling.LANCZOS)
    diffuse_and_specular = np.asarray(diffuse_and_specular).astype(np.float32)/255.0
    image_file = spear.path.realpath(images_dir, "_diffuse_and_specular.png")
    spear.image.save_image(image=diffuse_and_specular, image_file=image_file)

    # diffuse_only
    spatial_supersampling_factor = component_desc_map["diffuse_only"]["spatial_supersampling_factor"]
    diffuse_only = component_desc_map["diffuse_only"]["arrays"]["PostProcessInput2"][:,:,[0,1,2]].astype(np.float32)
    diffuse_only = np.power(np.maximum(tone_map_scale*diffuse_only, 0), tone_map_gamma) # use previous scale and gamma
    diffuse_only = np.clip(diffuse_only, 0.0, 1.0)
    diffuse_only = PIL.Image.fromarray((diffuse_only*255.0).astype(np.uint8))
    diffuse_only = diffuse_only.resize((diffuse_only.width // spatial_supersampling_factor, diffuse_only.height // spatial_supersampling_factor), resample=PIL.Image.Resampling.LANCZOS)
    diffuse_only = np.asarray(diffuse_only).astype(np.float32)/255.0
    image_file = spear.path.realpath(images_dir, "_diffuse_only.png")
    spear.image.save_image(image=diffuse_only, image_file=image_file)

    # residual
    assert component_desc_map["diffuse_and_specular"]["spatial_supersampling_factor"] == component_desc_map["diffuse_only"]["spatial_supersampling_factor"]
    spatial_supersampling_factor = component_desc_map["diffuse_and_specular"]["spatial_supersampling_factor"]
    diffuse_and_specular = component_desc_map["diffuse_and_specular"]["arrays"]["PostProcessInput2"][:,:,[0,1,2]].astype(np.float32)
    diffuse_only = component_desc_map["diffuse_only"]["arrays"]["PostProcessInput2"][:,:,[0,1,2]].astype(np.float32)
    residual = diffuse_and_specular - diffuse_only
    residual = np.power(np.maximum(tone_map_scale*residual, 0.0), tone_map_gamma) # use previous scale and gamma
    residual = np.clip(residual, 0.0, 1.0)
    residual = PIL.Image.fromarray((residual*255.0).astype(np.uint8))
    residual = residual.resize((residual.width // spatial_supersampling_factor, residual.height // spatial_supersampling_factor), resample=PIL.Image.Resampling.LANCZOS)
    residual = np.asarray(residual).astype(np.float32)/255.0
    image_file = spear.path.realpath(images_dir, "_residual.png")
    spear.image.save_image(image=residual, image_file=image_file)

    # terminate actors and components
    with instance.begin_frame():
        pass
    with instance.end_frame():
        for component_desc in component_descs:
            component_desc["component"].terminate_sp_funcs()
            component_desc["component"].Terminate()
        game.unreal_service.destroy_actor(actor=bp_camera_sensor)

        # terminate segmentation service
        game.segmentation_service.terminate()

        # restore rendering quality
        game.rendering_quality_service.restore_rendering_quality()

        # # restore quality levels from our own customization
        # game.rendering_quality_service.log_quality_levels(label="Restoring quality levels:", quality_levels=previous_quality_levels)
        # game.cdo.USpScalability.SetQualityLevels(QualityLevels=previous_quality_levels)

    spear.log("Done.")
