#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import argparse
import json
import os
import spear
import unreal_geometry_utils


parser = argparse.ArgumentParser()
parser.add_argument("--pipeline-dir", required=True)
args = parser.parse_args()

assert os.path.exists(args.pipeline_dir)


def process_scene():

    unreal_metadata_dir = spear.path.realpath(args.pipeline_dir, "unreal_metadata")
    unreal_metadata_actors_json_file = spear.path.realpath(unreal_metadata_dir, "scene.json")
    spear.log("Reading JSON file: ", unreal_metadata_actors_json_file)
    assert os.path.exists(unreal_metadata_actors_json_file)
    with open(unreal_metadata_actors_json_file, "r") as f:
        actors_json = json.load(f)

    # In editor/export_unreal_geometry.py, we only export geometry for actors for which relevant_for_level_bounds
    # is True. We apply the same filter here to limit our kinematic tree scene representation to only include
    # actors that have exported scene geometry.

    actors = actors_json
    actors = { actor_name: actor_desc for actor_name, actor_desc in actors.items() if actor_desc["root_component"] is not None }

    actors = { actor_name: actor_desc for actor_name, actor_desc in actors.items() if actor_desc["editor_properties"]["relevant_for_level_bounds"] }
    actors = { actor_name: get_kinematic_tree(actor_desc=actor_desc) for actor_name, actor_desc in actors.items() }
    actors = { actor_name: actor_kinematic_tree for actor_name, actor_kinematic_tree in actors.items() if actor_kinematic_tree["root_node"] is not None }

    kinematic_trees_dir = spear.path.realpath(args.pipeline_dir, "kinematic_trees")
    kinematic_trees_actors_json_file = spear.path.realpath(kinematic_trees_dir, "scene.json")
    spear.log("Writing JSON file: ", kinematic_trees_actors_json_file)
    os.makedirs(kinematic_trees_dir, exist_ok=True)
    with open(kinematic_trees_actors_json_file, "w") as f:
        json.dump(actors, f, indent=4, sort_keys=True)

    spear.log("Done.")

def get_kinematic_tree(actor_desc):
    actor_name = actor_desc["name"]
    spear.log("Processing actor: ", actor_name)
    return {
        "root_node": get_kinematic_tree_node(
            actor_name=actor_name,
            component_desc=actor_desc["root_component"],
            component_is_root_within_node=True,
            transform_node_from_parent_component=spear.math.get_identity_transform(),
            log_prefix_str="    "),
        "stable_name": actor_desc["stable_name"]}

def get_kinematic_tree_node(actor_name, component_desc, component_is_root_within_node, transform_node_from_parent_component, log_prefix_str):

    component_name = component_desc["stable_name"]
    has_valid_geometry = False
    kinematic_tree_node = {
        "children_nodes": {},
        "name": component_name,
        "pipeline_info": {},
        "static_mesh_components": {},
        "transform_parent_node_from_current_node": spear.math.get_identity_transform()}

    spear.log(f"{log_prefix_str}Getting kinematic tree node for component: {component_name}")

    # Only process SceneComponents with no absolute transforms.
    if component_desc["class"] in unreal_geometry_utils.scene_component_classes and not _any_component_transform_absolute(component_desc=component_desc):

        transform = spear.json.to_spear_transform_from_json_component(json_component=component_desc)
        transform_parent_component_from_current_component = transform["transform"]
        is_absolute_location = transform["is_absolute_location"]
        is_absolute_rotation = transform["is_absolute_rotation"]
        is_absolute_scale = transform["is_absolute_scale"]

        transform_node_from_current_component = spear.math.compose_component_transforms(
            transforms=[transform_node_from_parent_component, transform_parent_component_from_current_component],
            is_absolute_location=[is_absolute_location], is_absolute_rotation=[is_absolute_rotation], is_absolute_scale=[is_absolute_scale],
            as_spear=True)

        # If the current component is the root component within its node, then the accumulated transform maps from the
        # current node to the parent node, and only an identity transform is needed to map from the current component to
        # the current node.
        if component_is_root_within_node:
            kinematic_tree_node["transform_parent_node_from_current_node"] = transform_node_from_current_component
            transform_node_from_current_component = spear.math.get_identity_transform()

        # Only attempt to add geometry to the current node if the current component is a StaticMeshComponent...
        if component_desc["class"] in unreal_geometry_utils.static_mesh_component_classes:

            # ...that refers to a non-null StaticMesh asset.
            static_mesh_desc = component_desc["editor_properties"]["static_mesh"]
            if static_mesh_desc is not None:
                spear.log(f"{log_prefix_str}Component is a StaticMeshComponent with valid geometry.")

                has_valid_geometry = True

                # The accumulated transform maps from the current component to the current node.
                component_desc["pipeline_info"]["generate_kinematic_trees"] = {}
                component_desc["pipeline_info"]["generate_kinematic_trees"]["transform_current_node_from_current_component"] = transform_node_from_current_component

                kinematic_tree_node["static_mesh_components"][component_name] = component_desc

        # Partition the child components into PhysicsConstraintComponents (ignoring PhysicsConstraintComponents
        # with absolute transforms) and all other components.
        physics_constraint_components = component_desc["children_components"]
        physics_constraint_components = { name: desc for name, desc in physics_constraint_components.items() if desc["class"] in unreal_geometry_utils.physics_constraint_component_classes }
        physics_constraint_components = { name: desc for name, desc in physics_constraint_components.items() if not _any_component_transform_absolute(component_desc=desc) }

        children_components = component_desc["children_components"]
        children_components = { name: desc for name, desc in children_components.items() if desc["class"] not in unreal_geometry_utils.physics_constraint_component_classes }

        # Recurse for each child component.
        for child_component_name, child_component_desc in children_components.items():
            spear.log(f"{log_prefix_str}Processing child component: {child_component_name}")

            # Determine whether or not the child component is constrained to the current component via a valid
            # PhysicsConstraintComponent. When constructing our kinematic tree representation, we ignore all
            # PhysicsConstraintComponents with absolute transforms.
            physics_constraint_component_descs = []
            for physics_constraint_component_name, physics_constraint_component_desc in physics_constraint_components.items():

                constraint_actor1 = physics_constraint_component_desc["editor_properties"]["constraint_actor1"]
                constraint_actor2 = physics_constraint_component_desc["editor_properties"]["constraint_actor2"]
                component_name1 = physics_constraint_component_desc["editor_properties"]["component_name1"]["editor_properties"]["component_name"]
                component_name2 = physics_constraint_component_desc["editor_properties"]["component_name2"]["editor_properties"]["component_name"]

                # TODO: need to change so that component 1 is the child and component 2 is the parent to match Unreal's
                # convention
                child_component_constrained_by_physics_constraint_component = \
                    (constraint_actor1 is None or constraint_actor1["name"] == actor_name) and \
                    (constraint_actor2 is None or constraint_actor2["name"] == actor_name) and \
                    component_name1 == component_desc["unreal_name"] and \
                    component_name2 == child_component_desc["unreal_name"]

                if child_component_constrained_by_physics_constraint_component:
                    physics_constraint_component_descs.append(physics_constraint_component_desc)
                    spear.log(f"{log_prefix_str}Current component constrained to child component via PhysicsConstraintComponent: {physics_constraint_component_name}")

            spear.log(
                log_prefix_str,
                "PhysicsConstraintComponents constraining current component and child component: ",
                len(physics_constraint_component_descs))
            spear.log(f"{log_prefix_str}Getting kinematic tree node for child component: {child_component_name}")

            # When constructing our kinematic tree representation, we allow at most one PhysicsConstraintComponent
            # between a parent component and a child component. If a parent component and a child component are
            # constrained by more than one PhysicsConstraintComponent, then we ignore both.
            child_component_is_root_within_node = len(physics_constraint_component_descs) == 1

            child_component_kinematic_tree_node = get_kinematic_tree_node(
                actor_name=actor_name,
                component_desc=child_component_desc,
                component_is_root_within_node=child_component_is_root_within_node,
                transform_node_from_parent_component=transform_node_from_current_component,
                log_prefix_str=log_prefix_str+"    ")

            if child_component_kinematic_tree_node is not None:
                spear.log(f"{log_prefix_str}Kinematic tree node for child component has valid geometry.")
                has_valid_geometry = True

                # If the child component is the root component within its node, i.e., if there is a
                # PhysicsConstraintComponent constraining the current component and the child component, then we add the
                # child component's node as a child of the current node.
                if child_component_is_root_within_node:
                    spear.log(f"{log_prefix_str}Adding child component to kinematic tree as a new node.")

                    assert child_component_name not in kinematic_tree_node["children_nodes"].keys()
                    assert len(physics_constraint_component_descs) == 1

                    physics_constraint_component_desc = physics_constraint_component_descs[0]

                    transform = spear.json.to_spear_transform_from_json_component(json_component=physics_constraint_component_desc)
                    transform_current_component_from_child_physics_constraint_component = transform["transform"]
                    is_absolute_location = transform["is_absolute_location"]
                    is_absolute_rotation = transform["is_absolute_rotation"]
                    is_absolute_scale = transform["is_absolute_scale"]

                    transform_node_from_child_physics_constraint_component = spear.math.compose_component_transforms(
                        transforms=[transform_node_from_current_component, transform_current_component_from_child_physics_constraint_component],
                        is_absolute_location=[is_absolute_location], is_absolute_rotation=[is_absolute_rotation], is_absolute_scale=[is_absolute_scale],
                        as_spear=True)

                    physics_constraint_component_desc["pipeline_info"]["generate_kinematic_trees"] = {}
                    physics_constraint_component_desc["pipeline_info"]["generate_kinematic_trees"]["transform_current_node_from_current_component"] = \
                        transform_node_from_child_physics_constraint_component

                    kinematic_tree_node["children_nodes"][child_component_name] = {
                        "node": child_component_kinematic_tree_node,
                        "physics_constraint_component": physics_constraint_component_desc}

                # Otherwise, we absorb the child component's node into the current node, i.e., we merge
                # "static_mesh_components" and "children_nodes" respectively.
                else:
                    spear.log(f"{log_prefix_str}Adding child component to kinematic tree by merging with current node.")

                    ktn = kinematic_tree_node
                    child_component_ktn = child_component_kinematic_tree_node
                    assert set(ktn["static_mesh_components"].keys()) & set(child_component_ktn["static_mesh_components"].keys()) == set()
                    ktn["static_mesh_components"].update(child_component_ktn["static_mesh_components"])
                    assert set(ktn["children_nodes"].keys()) & set(child_component_ktn["children_nodes"].keys()) == set()
                    ktn["children_nodes"].update(child_component_ktn["children_nodes"])

            else:
                spear.log(f"{log_prefix_str}Kinematic tree node for child component does not have valid geometry.")

    if has_valid_geometry:
        spear.log(f"{log_prefix_str}Kinematic tree node for component has valid geometry.")
        return kinematic_tree_node
    else:
        spear.log(f"{log_prefix_str}Kinematic tree node for component does not have valid geometry.")
        return None


def _any_component_transform_absolute(component_desc):

    absolute_location = component_desc["editor_properties"]["absolute_location"]
    absolute_rotation = component_desc["editor_properties"]["absolute_rotation"]
    absolute_scale    = component_desc["editor_properties"]["absolute_scale"]

    return absolute_location or absolute_rotation or absolute_scale


if __name__ == "__main__":
    process_scene()
