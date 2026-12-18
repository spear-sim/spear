#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import posixpath
import spear
import unreal


material_dir = "/SpContent/Materials"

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

# The color for each custom stencil value in PPM_SpDebugSegmentationVisualizer.
stencil_colors = [
    (  0,   0,   0),
    (153, 108,   6),
    (112, 105, 191),
    ( 89, 121,  72),
    (190, 225,  64),
    (206, 190,  59),
    ( 81,  13,  36),
    (115, 176, 195),
    (161, 171,  27),
    (135, 169, 180),
    ( 29,  26, 199),
    (102,  16, 239),
    (242, 107, 146),
    (156, 198,  23),
    ( 49,  89, 160),
    ( 68, 218, 116),
    ( 11, 236,   9),
    (196,  30,   8),
    (121,  67,  28),
    (  0,  53,  65),
    (146,  52,  70),
    (226, 149, 143),
    (151, 126, 171),
    (194,  39,   7),
    (205, 120, 161),
    (212,  51,  60),
    (211,  80, 208),
    (189, 135, 188),
    ( 54,  72, 205),
    (103, 252, 157),
    (124,  21, 123),
    ( 19, 132,  69),
    (195, 237, 132),
    ( 94, 253, 175),
    (182, 251,  87),
    ( 90, 162, 242),
    (199,  29,   1),
    (254,  12, 229),
    ( 35, 196, 244),
    (220, 163,  49),
    ( 86, 254, 214),
    (152,   3, 129),
    ( 92,  31, 106),
    (207, 229,  90),
    (125,  75,  48),
    ( 98,  55,  74),
    (126, 129, 238),
    (222, 153, 109),
    ( 85, 152,  34),
    (173,  69,  31),
    ( 37, 128, 125),
    ( 58,  19,  33),
    (134,  57, 119),
    (218, 124, 115),
    (120,   0, 200),
    (225, 131,  92),
    (246,  90,  16),
    ( 51, 155, 241),
    (202,  97, 155),
    (184, 145, 182),
    ( 96, 232,  44),
    (133, 244, 133),
    (180, 191,  29),
    (  1, 222, 192),
    ( 99, 242, 104),
    ( 91, 168, 219),
    ( 65,  54, 217),
    (148,  66, 130),
    (203, 102, 204),
    (216,  78,  75),
    (234,  20, 250),
    (109, 206,  24),
    (164, 194,  17),
    (157,  23, 236),
    (158, 114,  88),
    (245,  22, 110),
    ( 67,  17,  35),
    (181, 213,  93),
    (170, 179,  42),
    ( 52, 187, 148),
    (247, 200, 111),
    ( 25,  62, 174),
    (100,  25, 240),
    (191, 195, 144),
    (252,  36,  67),
    (241,  77, 149),
    (237,  33, 141),
    (119, 230,  85),
    ( 28,  34, 108),
    ( 78,  98, 254),
    (114, 161,  30),
    ( 75,  50, 243),
    ( 66, 226, 253),
    ( 46, 104,  76),
    (  8, 234, 216),
    ( 15, 241, 102),
    ( 93,  14,  71),
    (192, 255, 193),
    (253,  41, 164),
    ( 24, 175, 120),
    (185, 243, 231),
    (169, 233,  97),
    (243, 215, 145),
    ( 72, 137,  21),
    (160, 113, 101),
    (214,  92,  13),
    (167, 140, 147),
    (101, 109, 181),
    ( 53, 118, 126),
    (  3, 177,  32),
    ( 40,  63,  99),
    (186, 139, 153),
    ( 88, 207, 100),
    ( 71, 146, 227)]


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
    # PPM_CustomStencil and PPM_SpDebugSegmentation write CustomStencil/255 to EmissiveColor. PPM_CustomStencil also
    # writes CustomStencil/255 to Opacity.
    #

    for material_name, write_opacity in [("PPM_CustomStencil", True), ("PPM_SpDebugSegmentation", False)]:
        material = create_post_process_material(material_name=material_name)
        scene_texture = create_scene_texture_expression(material=material, scene_texture_id=unreal.SceneTextureId.PPI_CUSTOM_STENCIL, x=-400, y=0)
        constant = create_constant_expression(material=material, value=255.0, x=-336, y=160)
        divide = create_expression(material=material, expression_class=unreal.MaterialExpressionDivide, x=-160, y=0)
        connect(from_expression=scene_texture, to_expression=divide, to_input_name="A")
        connect(from_expression=constant, to_expression=divide, to_input_name="B")
        connect_material_property(from_expression=divide, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
        if write_opacity:
            connect_material_property(from_expression=divide, material_property=unreal.MaterialProperty.MP_OPACITY)
        save_material(material=material)

    #
    # PPM_SpDebugSegmentationVisualizer maps each CustomStencil value to a color in stencil_colors.
    #

    material = create_post_process_material(material_name="PPM_SpDebugSegmentationVisualizer")
    scene_texture = create_scene_texture_expression(material=material, scene_texture_id=unreal.SceneTextureId.PPI_CUSTOM_STENCIL, x=-640, y=0)
    stencil_to_rgb = create_expression(material=material, expression_class=unreal.MaterialExpressionCustom, x=-352, y=0)
    stencil_input = unreal.CustomInput()
    stencil_input.set_editor_property(name="input_name", value="Stencil")
    stencil_to_rgb.set_editor_property(name="inputs", value=[stencil_input])
    stencil_to_rgb.set_editor_property(name="output_type", value=unreal.CustomMaterialOutputType.CMOT_FLOAT3)
    stencil_to_rgb.set_editor_property(name="description", value="StencilToRGB")
    stencil_to_rgb.set_editor_property(
        name="code",
        value=
            "int STENCIL_TO_RGB_1D[] = {\n" +
            ",\n".join(f"    {r:3}, {g:3}, {b:3}" for r, g, b in stencil_colors) + "\n"
            "};\n"
            "\n"
            "int r = STENCIL_TO_RGB_1D[3*Stencil.x+0];\n"
            "int g = STENCIL_TO_RGB_1D[3*Stencil.x+1];\n"
            "int b = STENCIL_TO_RGB_1D[3*Stencil.x+2];\n"
            "\n"
            "return int3(r, g, b);")
    divide = create_expression(material=material, expression_class=unreal.MaterialExpressionDivide, x=-160, y=0)
    divide.set_editor_property(name="const_b", value=255.0)
    connect(from_expression=scene_texture, to_expression=stencil_to_rgb, to_input_name="Stencil")
    connect(from_expression=stencil_to_rgb, to_expression=divide, to_input_name="A")
    connect_material_property(from_expression=divide, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    save_material(material=material)

    #
    # PPM_SpDepthMeters writes the distance from the camera in meters to EmissiveColor, and PPM_SpDepthMetersVisualizer
    # writes the distance from the camera in units of 15 meters, clamped to [0, 1], to EmissiveColor.
    #

    material = create_post_process_material(material_name="PPM_SpDepthMeters")
    depth = create_depth_expressions(material=material, scale=100.0, x=-160, y=0)
    connect_material_property(from_expression=depth, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    save_material(material=material)

    material = create_post_process_material(material_name="PPM_SpDepthMetersVisualizer")
    depth = create_depth_expressions(material=material, scale=1500.0, x=-320, y=0)
    clamp = create_expression(material=material, expression_class=unreal.MaterialExpressionClamp, x=-160, y=0)
    connect(from_expression=depth, to_expression=clamp, to_input_name="")
    connect_material_property(from_expression=clamp, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    save_material(material=material)

    #
    # PPM_SpViewNormal writes the view-space normal to EmissiveColor, and the A value of the WorldNormal scene texture to
    # Opacity. PPM_SpViewNormalVisualizer writes (ViewNormal+1)/2, clamped to [0, 1], to EmissiveColor.
    #

    material = create_post_process_material(material_name="PPM_SpViewNormal")
    scene_texture, transform = create_world_normal_in_view_space_expressions(material=material, x=-288, y=0)
    break_out = create_break_out_float4_components_expression(material=material, x=-288, y=128)
    connect(from_expression=scene_texture, to_expression=break_out, to_input_name="Float4")
    connect_material_property(from_expression=transform, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    connect_material_property(from_expression=break_out, from_output_name="A", material_property=unreal.MaterialProperty.MP_OPACITY)
    save_material(material=material)

    material = create_post_process_material(material_name="PPM_SpViewNormalVisualizer")
    scene_texture, transform = create_world_normal_in_view_space_expressions(material=material, x=-704, y=0)
    add = create_expression(material=material, expression_class=unreal.MaterialExpressionAdd, x=-448, y=0)
    add.set_editor_property(name="const_b", value=1.0)
    divide = create_expression(material=material, expression_class=unreal.MaterialExpressionDivide, x=-304, y=0)
    divide.set_editor_property(name="const_b", value=2.0)
    clamp = create_expression(material=material, expression_class=unreal.MaterialExpressionClamp, x=-160, y=0)
    connect(from_expression=transform, to_expression=add, to_input_name="A")
    connect(from_expression=add, to_expression=divide, to_input_name="A")
    connect(from_expression=divide, to_expression=clamp, to_input_name="")
    connect_material_property(from_expression=clamp, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    save_material(material=material)

    #
    # PPM_SpWorldPosition writes the world-space position to EmissiveColor.
    #

    material = create_post_process_material(material_name="PPM_SpWorldPosition")
    world_position = create_expression(material=material, expression_class=unreal.MaterialExpressionWorldPosition, x=-288, y=0)
    connect_material_property(from_expression=world_position, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    save_material(material=material)

    spear.log("Done.")
