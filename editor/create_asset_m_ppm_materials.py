#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import posixpath
import spear
import unreal


material_dir = "/SpCore/Materials"

asset_tools = unreal.AssetToolsHelpers.get_asset_tools()
editor_asset_subsystem = unreal.get_editor_subsystem(unreal.EditorAssetSubsystem)

break_out_float4_components = unreal.load_asset(name="/Engine/Functions/Engine_MaterialFunctions02/Utility/BreakOutFloat4Components")
assert isinstance(break_out_float4_components, unreal.MaterialFunction)

# Each PPM_* material in this list reads a G-buffer or scene texture, and writes its RGBA value to EmissiveColor and its
# A value to Opacity.
scene_texture_materials = [
    ("PPM_AmbientOcclusion",           unreal.SceneTextureId.PPI_AMBIENT_OCCLUSION),
    ("PPM_Anisotropy",                 unreal.SceneTextureId.PPI_ANISOTROPY),
    ("PPM_BaseColorAsStoredInGBuffer", unreal.SceneTextureId.PPI_STORED_BASE_COLOR),
    ("PPM_BaseColorForLighting",       unreal.SceneTextureId.PPI_BASE_COLOR),
    ("PPM_CustomDepth",                unreal.SceneTextureId.PPI_CUSTOM_DEPTH),
    ("PPM_DiffuseColor",               unreal.SceneTextureId.PPI_DIFFUSE_COLOR),
    ("PPM_MaterialAO",                 unreal.SceneTextureId.PPI_MATERIAL_AO),
    ("PPM_Metallic",                   unreal.SceneTextureId.PPI_METALLIC),
    ("PPM_Opacity",                    unreal.SceneTextureId.PPI_OPACITY),
    ("PPM_PostProcessInput0",          unreal.SceneTextureId.PPI_POST_PROCESS_INPUT0),
    ("PPM_PostProcessInput1",          unreal.SceneTextureId.PPI_POST_PROCESS_INPUT1),
    ("PPM_PostProcessInput2",          unreal.SceneTextureId.PPI_POST_PROCESS_INPUT2),
    ("PPM_PostProcessInput3",          unreal.SceneTextureId.PPI_POST_PROCESS_INPUT3),
    ("PPM_PostProcessInput4",          unreal.SceneTextureId.PPI_POST_PROCESS_INPUT4),
    ("PPM_PostProcessInput5",          unreal.SceneTextureId.PPI_POST_PROCESS_INPUT5),
    ("PPM_PostProcessInput6",          unreal.SceneTextureId.PPI_POST_PROCESS_INPUT6),
    ("PPM_Roughness",                  unreal.SceneTextureId.PPI_ROUGHNESS),
    ("PPM_SceneDepth",                 unreal.SceneTextureId.PPI_SCENE_DEPTH),
    ("PPM_SeparateTranslucency",       unreal.SceneTextureId.PPI_SEPARATE_TRANSLUCENCY),
    ("PPM_ShadingModelColor",          unreal.SceneTextureId.PPI_SHADING_MODEL_COLOR),
    ("PPM_ShadingModelID",             unreal.SceneTextureId.PPI_SHADING_MODEL_ID),
    ("PPM_SpecularAsStoredInGBuffer",  unreal.SceneTextureId.PPI_STORED_SPECULAR),
    ("PPM_SpecularColor",              unreal.SceneTextureId.PPI_SPECULAR_COLOR),
    ("PPM_SpecularForLighting",        unreal.SceneTextureId.PPI_SPECULAR),
    ("PPM_SubsurfaceColor",            unreal.SceneTextureId.PPI_SUBSURFACE_COLOR),
    ("PPM_Velocity",                   unreal.SceneTextureId.PPI_VELOCITY),
    ("PPM_WorldNormal",                unreal.SceneTextureId.PPI_WORLD_NORMAL),
    ("PPM_WorldTangent",               unreal.SceneTextureId.PPI_WORLD_TANGENT)]

# Each PPM_* material in this list reads a path tracing buffer, and writes its RGB value to EmissiveColor and, if
# write_opacity is True, its A value to Opacity.
path_tracing_buffer_texture_materials = [
    ("PPM_PathTracingAlbedo",           unreal.PathTracingBufferTextureId.PTBT_ALBEDO,            False),
    ("PPM_PathTracingDenoisedRadiance", unreal.PathTracingBufferTextureId.PTBT_DENOISED_RADIANCE, True),
    ("PPM_PathTracingNormal",           unreal.PathTracingBufferTextureId.PTBT_NORMAL,            True),
    ("PPM_PathTracingRadiance",         unreal.PathTracingBufferTextureId.PTBT_RADIANCE,          True),
    ("PPM_PathTracingVariance",         unreal.PathTracingBufferTextureId.PTBT_VARIANCE,          True)]

def create_material(material_name):

    material_path = posixpath.join(material_dir, material_name)

    # remove existing material
    if unreal.EditorAssetLibrary.does_asset_exist(asset_path=material_path):
        spear.log("Asset exists, removing: ", material_path)
        success = unreal.EditorAssetLibrary.delete_asset(asset_path_to_delete=material_path)
        assert success

    # create material
    spear.log("Creating material: ", material_path)
    material = asset_tools.create_asset(asset_name=material_name, package_path=material_dir, asset_class=unreal.Material, factory=unreal.MaterialFactoryNew())
    assert isinstance(material, unreal.Material)

    return material


def create_post_process_material(material_name):
    material = create_material(material_name=material_name)
    material.set_editor_property(name="material_domain", value=unreal.MaterialDomain.MD_POST_PROCESS)
    material.set_editor_property(name="shading_model", value=unreal.MaterialShadingModel.MSM_UNLIT)
    material.set_editor_property(name="allow_negative_emissive_color", value=True)
    material.set_editor_property(name="blendable_output_alpha", value=True)
    return material


def create_expression(material, expression_class, x, y):
    expression = unreal.MaterialEditingLibrary.create_material_expression(material=material, expression_class=expression_class, node_pos_x=x, node_pos_y=y)
    assert expression is not None
    return expression


def create_constant_expression(material, value, x, y):
    expression = create_expression(material=material, expression_class=unreal.MaterialExpressionConstant, x=x, y=y)
    expression.set_editor_property(name="r", value=value)
    return expression


def create_scene_texture_expression(material, scene_texture_id, x, y):
    expression = create_expression(material=material, expression_class=unreal.MaterialExpressionSceneTexture, x=x, y=y)
    expression.set_editor_property(name="scene_texture_id", value=scene_texture_id)
    return expression


def create_break_out_float4_components_expression(material, x, y):
    expression = create_expression(material=material, expression_class=unreal.MaterialExpressionMaterialFunctionCall, x=x, y=y)
    expression.set_editor_property(name="material_function", value=break_out_float4_components)
    return expression


def create_world_normal_in_view_space_expressions(material, x, y):
    scene_texture = create_scene_texture_expression(material=material, scene_texture_id=unreal.SceneTextureId.PPI_WORLD_NORMAL, x=x-256, y=y)
    transform = create_expression(material=material, expression_class=unreal.MaterialExpressionTransform, x=x, y=y)
    transform.set_editor_property(name="transform_source_type", value=unreal.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_WORLD)
    transform.set_editor_property(name="transform_type", value=unreal.MaterialVectorCoordTransform.TRANSFORM_VIEW)
    connect(from_expression=scene_texture, to_expression=transform, to_input_name="")
    return scene_texture, transform


# Create expressions that compute length(WorldPosition - CameraPositionWS) / scale.
def create_depth_expressions(material, scale, x, y):

    world_position = create_expression(material=material, expression_class=unreal.MaterialExpressionWorldPosition, x=x-640, y=y)
    camera_position = create_expression(material=material, expression_class=unreal.MaterialExpressionCameraPositionWS, x=x-640, y=y+160)
    subtract = create_expression(material=material, expression_class=unreal.MaterialExpressionSubtract, x=x-368, y=y)
    length = create_expression(material=material, expression_class=unreal.MaterialExpressionLength, x=x-160, y=y)
    constant = create_constant_expression(material=material, value=scale, x=x-224, y=y+80)
    divide = create_expression(material=material, expression_class=unreal.MaterialExpressionDivide, x=x, y=y)

    connect(from_expression=world_position, to_expression=subtract, to_input_name="A")
    connect(from_expression=camera_position, to_expression=subtract, to_input_name="B")
    connect(from_expression=subtract, to_expression=length, to_input_name="")
    connect(from_expression=length, to_expression=divide, to_input_name="A")
    connect(from_expression=constant, to_expression=divide, to_input_name="B")

    return divide


def connect(from_expression, to_expression, to_input_name, from_output_name=""):
    success = unreal.MaterialEditingLibrary.connect_material_expressions(
        from_expression=from_expression, from_output_name=from_output_name, to_expression=to_expression, to_input_name=to_input_name)
    assert success


def connect_material_property(from_expression, material_property, from_output_name=""):
    success = unreal.MaterialEditingLibrary.connect_material_property(from_expression=from_expression, from_output_name=from_output_name, property_=material_property)
    assert success


def save_material(material):
    unreal.MaterialEditingLibrary.recompile_material(material=material)
    spear.log("Saving material: ", material.get_path_name())
    success = editor_asset_subsystem.save_loaded_asset(asset_to_save=material)
    assert success


if __name__ == "__main__":

    for material_name, scene_texture_id in scene_texture_materials:
        material = create_post_process_material(material_name=material_name)
        scene_texture = create_scene_texture_expression(material=material, scene_texture_id=scene_texture_id, x=-560, y=0)
        break_out = create_break_out_float4_components_expression(material=material, x=-272, y=96)
        connect(from_expression=scene_texture, to_expression=break_out, to_input_name="Float4")
        connect_material_property(from_expression=scene_texture, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
        connect_material_property(from_expression=break_out, from_output_name="A", material_property=unreal.MaterialProperty.MP_OPACITY)
        save_material(material=material)

    for material_name, path_tracing_buffer_texture_id, write_opacity in path_tracing_buffer_texture_materials:
        material = create_post_process_material(material_name=material_name)
        path_tracing_buffer_texture = create_expression(material=material, expression_class=unreal.MaterialExpressionPathTracingBufferTexture, x=-288, y=0)
        path_tracing_buffer_texture.set_editor_property(name="path_tracing_buffer_texture_id", value=path_tracing_buffer_texture_id)
        connect_material_property(from_expression=path_tracing_buffer_texture, from_output_name="RGB", material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
        if write_opacity:
            connect_material_property(from_expression=path_tracing_buffer_texture, from_output_name="A", material_property=unreal.MaterialProperty.MP_OPACITY)
        save_material(material=material)

    #
    # PPM_CustomStencil writes CustomStencil/255 to EmissiveColor and Opacity.
    #

    material = create_post_process_material(material_name="PPM_CustomStencil")
    scene_texture = create_scene_texture_expression(material=material, scene_texture_id=unreal.SceneTextureId.PPI_CUSTOM_STENCIL, x=-400, y=0)
    constant = create_constant_expression(material=material, value=255.0, x=-336, y=160)
    divide = create_expression(material=material, expression_class=unreal.MaterialExpressionDivide, x=-160, y=0)
    connect(from_expression=scene_texture, to_expression=divide, to_input_name="A")
    connect(from_expression=constant, to_expression=divide, to_input_name="B")
    connect_material_property(from_expression=divide, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    connect_material_property(from_expression=divide, material_property=unreal.MaterialProperty.MP_OPACITY)
    save_material(material=material)

    #
    # PPM_SpDepthMeters writes the distance from the camera in meters to EmissiveColor.
    #

    material = create_post_process_material(material_name="PPM_SpDepthMeters")
    depth = create_depth_expressions(material=material, scale=100.0, x=-160, y=0)
    connect_material_property(from_expression=depth, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    save_material(material=material)

    #
    # PPM_SpViewNormal writes the view-space normal to EmissiveColor, and the A value of the WorldNormal scene texture to
    # Opacity.
    #

    material = create_post_process_material(material_name="PPM_SpViewNormal")
    scene_texture, transform = create_world_normal_in_view_space_expressions(material=material, x=-288, y=0)
    break_out = create_break_out_float4_components_expression(material=material, x=-288, y=128)
    connect(from_expression=scene_texture, to_expression=break_out, to_input_name="Float4")
    connect_material_property(from_expression=transform, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    connect_material_property(from_expression=break_out, from_output_name="A", material_property=unreal.MaterialProperty.MP_OPACITY)
    save_material(material=material)

    #
    # PPM_SpWorldPosition writes the world-space position to EmissiveColor.
    #

    material = create_post_process_material(material_name="PPM_SpWorldPosition")
    world_position = create_expression(material=material, expression_class=unreal.MaterialExpressionWorldPosition, x=-288, y=0)
    connect_material_property(from_expression=world_position, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    save_material(material=material)

    spear.log("Done.")
