#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import posixpath
import spear
import unreal


material_dir = "/SpCore/Materials"

asset_tools = unreal.AssetToolsHelpers.get_asset_tools()
editor_asset_subsystem = unreal.get_editor_subsystem(unreal.EditorAssetSubsystem)

# The material inputs on a material's root node. When a material is edited in the material editor, the editor sets
# UseConstant to true on each input that isn't connected to an expression, and the material compiler uses the input's
# constant value instead of the material property's default value. Unreal's Python API doesn't expose these flags, so
# we set them ourselves to match the behavior of the material editor.
material_input_names = [
    "BaseColor", "Metallic", "Specular", "Roughness", "Anisotropy", "Normal", "Tangent", "EmissiveColor", "Opacity", "OpacityMask",
    "WorldPositionOffset", "Displacement", "SubsurfaceColor", "ClearCoat", "ClearCoatRoughness", "AmbientOcclusion", "Refraction",
    "PixelDepthOffset", "SurfaceThickness"]
num_customized_uvs = 8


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


def create_expression(material, expression_class, x, y):
    expression = unreal.MaterialEditingLibrary.create_material_expression(material=material, expression_class=expression_class, node_pos_x=x, node_pos_y=y)
    assert expression is not None
    return expression


def create_custom_expression(material, input_names, output_type, code, x, y):
    expression = create_expression(material=material, expression_class=unreal.MaterialExpressionCustom, x=x, y=y)
    inputs = []
    for input_name in input_names:
        custom_input = unreal.CustomInput()
        custom_input.set_editor_property(name="input_name", value=input_name)
        inputs.append(custom_input)
    expression.set_editor_property(name="inputs", value=inputs)
    expression.set_editor_property(name="output_type", value=output_type)
    expression.set_editor_property(name="code", value=code)
    return expression


def create_vector_parameter_expression(material, parameter_name, x, y):
    expression = create_expression(material=material, expression_class=unreal.MaterialExpressionVectorParameter, x=x, y=y)
    expression.set_editor_property(name="parameter_name", value=parameter_name)
    expression.set_editor_property(name="default_value", value=unreal.LinearColor(r=0.0, g=1.0, b=1.0, a=1.0))
    return expression


def create_scalar_parameter_expression(material, parameter_name, x, y):
    expression = create_expression(material=material, expression_class=unreal.MaterialExpressionScalarParameter, x=x, y=y)
    expression.set_editor_property(name="parameter_name", value=parameter_name)
    expression.set_editor_property(name="default_value", value=0.0)
    return expression


# Create expressions that compute a world position offset of scale*normalize(CameraPositionWS - WorldPosition), i.e.,
# an offset of length scale towards the camera. Unreal's Python API doesn't expose MP_WORLD_POSITION_OFFSET, so we
# return the final expression and connect it to the material's WorldPositionOffset input in set_material_inputs(...).
def create_world_position_offset_expressions(material, scale, x, y):

    world_position = create_expression(material=material, expression_class=unreal.MaterialExpressionWorldPosition, x=x-528, y=y+176)
    subtract = create_expression(material=material, expression_class=unreal.MaterialExpressionSubtract, x=x-304, y=y+96)
    normalize = create_expression(material=material, expression_class=unreal.MaterialExpressionNormalize, x=x-176, y=y+96)
    constant = create_expression(material=material, expression_class=unreal.MaterialExpressionConstant, x=x-176, y=y)
    constant.set_editor_property(name="r", value=scale)
    multiply = create_expression(material=material, expression_class=unreal.MaterialExpressionMultiply, x=x, y=y)
    camera_position = create_expression(material=material, expression_class=unreal.MaterialExpressionCameraPositionWS, x=x-496, y=y+64)

    connect(from_expression=camera_position, to_expression=subtract, to_input_name="A")
    connect(from_expression=world_position, to_expression=subtract, to_input_name="B")
    connect(from_expression=subtract, to_expression=normalize, to_input_name="VectorInput")
    connect(from_expression=constant, to_expression=multiply, to_input_name="A")
    connect(from_expression=normalize, to_expression=multiply, to_input_name="B")

    return multiply


def connect(from_expression, to_expression, to_input_name, from_output_name=""):
    success = unreal.MaterialEditingLibrary.connect_material_expressions(
        from_expression=from_expression, from_output_name=from_output_name, to_expression=to_expression, to_input_name=to_input_name)
    assert success


def connect_material_property(from_expression, material_property):
    success = unreal.MaterialEditingLibrary.connect_material_property(from_expression=from_expression, from_output_name="", property_=material_property)
    assert success


# Set material inputs that Unreal's Python API doesn't expose, i.e., the WorldPositionOffset input and the
# UseConstant and Constant values on each input, by setting properties on the material's UMaterialEditorOnlyData
# object directly. Must be called after all other inputs have been connected.
def set_material_inputs(editor, material, world_position_offset_expression, constants={}):

    material_name = material.get_name()
    editor_only_data = editor.unreal_service.load_object(uclass="UObject", name=f"{material.get_path_name()}:{material_name}EditorOnlyData")
    editor_only_data_properties = editor.unreal_service.get_properties_for_object(uobject=editor_only_data)

    properties = {}
    for material_input_name in material_input_names:
        properties[material_input_name] = {"UseConstant": editor_only_data_properties[material_input_name]["Expression"] == "None"}
    properties["CustomizedUVs"] = [{"UseConstant": True} for _ in range(num_customized_uvs)]
    properties["WorldPositionOffset"] = {"UseConstant": False, "Expression": world_position_offset_expression.get_path_name()}
    for material_input_name, constant in constants.items():
        assert properties[material_input_name]["UseConstant"]
        properties[material_input_name]["Constant"] = constant

    editor.unreal_service.set_properties_for_object(uobject=editor_only_data, properties=properties)


def save_material(material):
    unreal.MaterialEditingLibrary.recompile_material(material=material)
    spear.log("Saving material: ", material.get_path_name())
    success = editor_asset_subsystem.save_loaded_asset(asset_to_save=material)
    assert success


@spear.editor.script
def script():

    instance = spear.Instance()
    editor = yield from instance.get_editor_in_editor_script()

    #
    # M_SpProxyId_Diffuse is used by ProxyIdsComponentManagerVisualizer (see ProxyMeshComponentManager.h) for static,
    # spline, and skeletal mesh components. Each material slot is assigned a dynamic material instance whose BaseColor
    # parameter is set to the visualizer color for its ID.
    #

    material = create_material(material_name="M_SpProxyId_Diffuse")
    material.set_editor_property(name="used_with_nanite", value=True)
    material.set_editor_property(name="used_with_skeletal_mesh", value=True)
    material.set_editor_property(name="used_with_morph_targets", value=True)
    material.set_editor_property(name="used_with_spline_meshes", value=True)

    base_color = create_vector_parameter_expression(material=material, parameter_name="BaseColor", x=-288, y=-16)
    world_position_offset = create_world_position_offset_expressions(material=material, scale=1.0, x=-176, y=368)
    connect_material_property(from_expression=base_color, material_property=unreal.MaterialProperty.MP_BASE_COLOR)

    with instance.begin_frame():
        set_material_inputs(editor=editor, material=material, world_position_offset_expression=world_position_offset, constants={"Roughness": 1.0, "Specular": 0.0})
    yield
    with instance.end_frame():
        pass
    yield

    save_material(material=material)

    #
    # M_SpProxyId_Emissive is used by ProxyIdsComponentManager (see ProxyMeshComponentManager.h) for static, spline, and
    # skeletal mesh components. Each material slot is assigned a dynamic material instance whose EmissiveColor parameter
    # is set to its encoded ID (see ProxyMeshComponentManager::getIdAsLinearColor(...)).
    #

    material = create_material(material_name="M_SpProxyId_Emissive")
    material.set_editor_property(name="shading_model", value=unreal.MaterialShadingModel.MSM_UNLIT)
    material.set_editor_property(name="allow_negative_emissive_color", value=True)
    material.set_editor_property(name="pixel_depth_offset_mode", value=unreal.PixelDepthOffsetMode.PDOM_LEGACY)
    material.set_editor_property(name="used_with_nanite", value=True)
    material.set_editor_property(name="used_with_skeletal_mesh", value=True)
    material.set_editor_property(name="used_with_morph_targets", value=True)
    material.set_editor_property(name="used_with_spline_meshes", value=True)

    emissive_color = create_vector_parameter_expression(material=material, parameter_name="EmissiveColor", x=-272, y=128)
    world_position_offset = create_world_position_offset_expressions(material=material, scale=0.0, x=-192, y=368)
    connect_material_property(from_expression=emissive_color, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)

    with instance.begin_frame():
        set_material_inputs(editor=editor, material=material, world_position_offset_expression=world_position_offset)
    yield
    with instance.end_frame():
        pass
    yield

    save_material(material=material)

    #
    # M_SpProxyId_Diffuse_Instanced is used by ProxyIdsComponentManagerVisualizer (see ProxyMeshComponentManager.h) for
    # instanced static mesh components. Each instance stores a table of colors in its per-instance custom data, with one
    # RGB color for each material slot, and each material slot looks up its color at index 3*MaterialSlotIndex in the
    # table. The built-in PerInstanceCustomData expression only supports a constant index, so we use a Custom expression
    # to look up the color at a parameterized index.
    #

    material = create_material(material_name="M_SpProxyId_Diffuse_Instanced")
    material.set_editor_property(name="used_with_nanite", value=True)
    material.set_editor_property(name="used_with_instanced_static_meshes", value=True)

    world_position_offset = create_world_position_offset_expressions(material=material, scale=1.0, x=-176, y=368)

    material_slot_index = create_scalar_parameter_expression(material=material, parameter_name="MaterialSlotIndex", x=-800, y=0)

    # The material only enables per-instance custom data if it contains a PerInstanceCustomData expression, so we
    # connect one to an unused input on our Custom expression.
    per_instance_custom_data = create_expression(material=material, expression_class=unreal.MaterialExpressionPerInstanceCustomData, x=-800, y=150)
    per_instance_custom_data.set_editor_property(name="data_index", value=0)

    base_color = create_custom_expression(
        material=material,
        input_names=["MaterialSlotIndex", "PerInstanceCustomData"],
        output_type=unreal.CustomMaterialOutputType.CMOT_FLOAT3,
        code=
            "uint i =\n"
            "    3*(uint)MaterialSlotIndex;\n"
            "return\n"
            "    float3(\n"
            "        GetPerInstanceCustomData(\n"
            "            Parameters,\n"
            "            i+0,\n"
            "            0.0f),\n"
            "        GetPerInstanceCustomData(\n"
            "            Parameters,\n"
            "            i+1,\n"
            "            1.0f),\n"
            "        GetPerInstanceCustomData(\n"
            "            Parameters,\n"
            "            i+2,\n"
            "            1.0f));",
        x=-400,
        y=0)
    connect(from_expression=material_slot_index, to_expression=base_color, to_input_name="MaterialSlotIndex")
    connect(from_expression=per_instance_custom_data, to_expression=base_color, to_input_name="PerInstanceCustomData")
    connect_material_property(from_expression=base_color, material_property=unreal.MaterialProperty.MP_BASE_COLOR)

    with instance.begin_frame():
        set_material_inputs(editor=editor, material=material, world_position_offset_expression=world_position_offset, constants={"Roughness": 1.0, "Specular": 0.0})
    yield
    with instance.end_frame():
        pass
    yield

    save_material(material=material)

    #
    # M_SpProxyId_Emissive_Instanced is used by ProxyIdsComponentManager (see ProxyMeshComponentManager.h) for instanced
    # static mesh components. It computes each instance's ID as InitialId + PerInstanceCustomData[0], where PerInstanceCustomData[0]
    # stores the instance's index, and encodes the ID as an emissive color in the same way as ProxyMeshComponentManager::getIdAsLinearColor(...),
    # i.e., ((id >> 16) & 0xff, (id >> 8) & 0xff, (id >> 0) & 0xff) / 255. IDs are <= 0xffffff, so they are exactly
    # representable as floats, and can therefore be converted to uints exactly.
    #

    material = create_material(material_name="M_SpProxyId_Emissive_Instanced")
    material.set_editor_property(name="shading_model", value=unreal.MaterialShadingModel.MSM_UNLIT)
    material.set_editor_property(name="allow_negative_emissive_color", value=True)
    material.set_editor_property(name="pixel_depth_offset_mode", value=unreal.PixelDepthOffsetMode.PDOM_LEGACY)
    material.set_editor_property(name="used_with_nanite", value=True)
    material.set_editor_property(name="used_with_skeletal_mesh", value=True)
    material.set_editor_property(name="used_with_instanced_static_meshes", value=True)

    world_position_offset = create_world_position_offset_expressions(material=material, scale=0.0, x=-192, y=368)

    initial_id = create_scalar_parameter_expression(material=material, parameter_name="InitialId", x=-800, y=0)

    instance_index = create_expression(material=material, expression_class=unreal.MaterialExpressionPerInstanceCustomData, x=-800, y=150)
    instance_index.set_editor_property(name="data_index", value=0)

    emissive_color = create_custom_expression(
        material=material,
        input_names=["InitialId", "InstanceIndex"],
        output_type=unreal.CustomMaterialOutputType.CMOT_FLOAT3,
        code=
            "uint id =\n"
            "    (uint)InitialId +\n"
            "    (uint)InstanceIndex;\n"
            "return\n"
            "    float3(\n"
            "        (id >> 16) & 0xff,\n"
            "        (id >> 8) & 0xff,\n"
            "        (id >> 0) & 0xff) / 255.0f;",
        x=-400,
        y=0)
    connect(from_expression=initial_id, to_expression=emissive_color, to_input_name="InitialId")
    connect(from_expression=instance_index, to_expression=emissive_color, to_input_name="InstanceIndex")
    connect_material_property(from_expression=emissive_color, material_property=unreal.MaterialProperty.MP_EMISSIVE_COLOR)

    with instance.begin_frame():
        set_material_inputs(editor=editor, material=material, world_position_offset_expression=world_position_offset)
    yield
    with instance.end_frame():
        pass
    yield

    save_material(material=material)

    spear.log("Done.")


if __name__ == "__main__":
    script()
