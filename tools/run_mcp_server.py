#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

try:
    import spear
except:
    import sys
    print("ERROR: Couldn't import spear. You need to run the spear-mcp server from a Python environment that has the spear Python package installed.", file=sys.stderr)
    raise

import ast
import colorsys
import cv2
import inspect
import mcp
import numpy as np
import os
import traceback


#
# Constants
#

_allowed_builtin_names = [
    "abs", "all", "any", "ArithmeticError", "AssertionError", "AttributeError", "bin", "bool", "bytes", "callable", "chr", "complex", "dict",
    "divmod", "enumerate", "Exception", "filter", "float", "format", "frozenset", "hash", "hex", "IndexError", "int", "isinstance", "iter",
    "KeyError", "len", "list", "LookupError", "map", "max", "min", "next", "NotImplementedError", "oct", "ord", "OverflowError", "pow", "range",
    "repr", "reversed", "round", "RuntimeError", "set", "slice", "sorted", "StopIteration", "str", "sum", "tuple", "TypeError", "ValueError",
    "ZeroDivisionError", "zip"]

_allowed_builtins_str = "{" + ", ".join([ f"'{name}': {name}" for name in _allowed_builtin_names ]) + "}"
_allowed_safe_import_names = ["_strptime", "copy", "datetime", "inspect", "json", "math", "numpy", "re", "time", "traceback"]

# This list must be synchronized with the banned names in docs/agents.mcp_usage.md.
_banned_names = {
    "__bases__", "__builtins__", "__class__", "__code__", "__dict__", "__func__", "__getattr__", "__getattribute__", "__getitem__", "__getstate__",
    "__globals__", "__import__", "__locals__", "__reduce__", "__reduce_ex__", "__self__", "__subclasses__", "__traceback__", "__wrapped__", "bltns", "builtins",
    "compile", "delattr", "eval", "exec", "f_builtins", "f_globals", "get_default_log_enabled", "get_editor", "get_game", "getattr", "getattr_static",
    "importlib", "inspect", "log_utils", "open", "OpenLevel", "os", "pathlib", "print", "python_service", "register_log_func", "remove_path",
    "set_default_log_enabled", "setattr", "shutil", "socket", "subprocess", "sys", "traceback", "unregister_log_func"}

_exec_namespace_names = [
    "after_execute", "before_execute", "copy", "datetime", "editor", "game", "instance", "json", "math", "np", "re", "spear", "time", "viewport_desc"]

_save_dir = spear.path.realpath(os.path.dirname(__file__), "tmp", "spear_mcp")
_max_image_dim = 512

_stable_name_camera_sensor = "__SP_CAMERA_SENSOR__"
_camera_component_names = {
    "final_tone_curve_hdr": "DefaultSceneRoot.final_tone_curve_hdr",
    "object_ids_uint8": "DefaultSceneRoot.sp_object_ids_uint8",
    "sp_depth_meters": "DefaultSceneRoot.sp_depth_meters",
    "sp_world_position": "DefaultSceneRoot.sp_world_position",
    "world_normal": "DefaultSceneRoot.world_normal"}
_M_hypersim_camera_from_unreal_camera = np.matrix([[0, 1, 0], [0, 0, 1], [-1, 0, 0]], dtype=np.float32)


#
# Code snippets
#

# {numpy, spear, unreal} get imported implicitly by PythonService so there is no need to include them here
_exec_import_str = \
"""
import copy
import datetime
import json
import math
import re
import time
"""

_safe_import_func_str = \
f"""
import builtins

def _safe_import(name, globals=None, locals=None, fromlist=(), level=0):
    if level != 0 or name.split(".")[0] not in {_allowed_safe_import_names!r}:
        message = f"ERROR: import rejected: name={{name!r}}, level={{level}}, fromlist={{fromlist!r}}. When using the spear-mcp __import__ function, the only allowed imports are {_allowed_safe_import_names}."
        spear.log(message)
        raise ImportError(message)
    return builtins.__import__(name, globals=globals, locals=locals, fromlist=fromlist, level=level)
"""

_exec_namespace_update_str = \
f"""
_exec_namespace["__builtins__"] = {_allowed_builtins_str}
_exec_namespace["__builtins__"]["__import__"] = _safe_import
_exec_namespace["copy"] = copy
_exec_namespace["datetime"] = datetime
_exec_namespace["json"] = json
_exec_namespace["math"] = math
_exec_namespace["np"] = np
_exec_namespace["re"] = re
_exec_namespace["spear"] = spear
_exec_namespace["time"] = time
"""

_exec_namespace_initialize_str_editor = \
f"""
if "_exec_namespace" not in globals():
    _exec_namespace = {{}}
"""

_exec_namespace_update_str_editor = \
f"""
{_exec_namespace_update_str}
_exec_namespace["unreal"] = unreal
"""


#
# Deferred imports
#

exec(_exec_import_str)
exec(_safe_import_func_str)


#
# Global state
#

_mcp = mcp.server.fastmcp.FastMCP("spear")

_instance = None
_game = None
_editor = None
_world_descs = None
_exec_namespace = {}
_before_execute_populated = False
_after_execute_populated = False


#
# MCP tools
#

@_mcp.tool()
def get_viewport_data():
    global _before_execute_populated, _after_execute_populated
    _before_execute_populated = False
    _after_execute_populated = False

    try:
        success, world_desc = _tool_prefix()
        if not success:
            _log_status()
            return _get_log()

        _tool_suffix(world_desc=world_desc)
        return _get_log()

    except Exception:
        log(f"INTERNAL EXCEPTION:\n{traceback.format_exc()}")
        return _get_log()


@_mcp.tool()
def execute_code(code):
    global _before_execute_populated, _after_execute_populated
    _before_execute_populated = False
    _after_execute_populated = False

    try:
        success = _validate_code(code=code)
        if not success:
            _log_status()
            return _get_log()

        success, world_desc = _tool_prefix()
        if not success:
            _log_status()
            return _get_log()

        # execute code
        log(f"Executing code:\n\n\n{code}\n\n")
        try:
            exec(code, _exec_namespace)
        except Exception:
            log(f"EXCEPTION:\n{traceback.format_exc()}")

        # attempt to clean up bad frame state
        if _instance._engine_service._frame_state == "idle":
            pass
        elif _instance._engine_service._frame_state == "executing_frame":
            log("ERROR: Agent code executed a begin_frame block without a matching end_frame block, executing empty end_frame block...")
            with _instance.end_frame():
                pass
        elif _instance._engine_service._frame_state == "error":
            log("ERROR: Instance is in an error state after executing agent code, attempting to re-initialize the instance in order to clean up...")
            _instance._engine_service.initialize()
        else:
            log(f'ERROR: Instance is in an unexpected frame state ("{_instance._engine_service._frame_state}"), attempting to re-initialize the instance in order to clean up...')
            _instance._engine_service.initialize()

        # this should always be true at this point, but we avoid asserting since the MCP server needs to keep running even if this assumption is ever violated
        if _instance._engine_service._frame_state == "idle":
            _tool_suffix(world_desc=world_desc)
        else:
            log(f'ERROR: Instance is still in an unexpected frame state ("{_instance._engine_service._frame_state}"), giving up...')

        return _get_log()

    except Exception:
        log(f"INTERNAL EXCEPTION:\n{traceback.format_exc()}")
        return _get_log()


@_mcp.tool()
def execute_editor_code(code):
    global _before_execute_populated, _after_execute_populated
    _before_execute_populated = False
    _after_execute_populated = False

    try:
        success = _validate_code(code=code)
        if not success:
            _log_status()
            return _get_log()

        success, world_desc = _tool_prefix()
        if not success:
            _log_status()
            return _get_log()

        if _editor is None:
            log("ERROR: Editor not available.")
            _tool_suffix(world_desc=world_desc)
            return _get_log()

        # execute code
        log(f"Executing editor code:\n\n\n{code}\n\n")
        with _instance.begin_frame():
            try:
                _editor.python_service.execute_string(string=f"exec({code!r}, _exec_namespace)")
            except RuntimeError:
                log(f"EXCEPTION:\n{traceback.format_exc()}")
        with _instance.end_frame():
            pass

        _tool_suffix(world_desc=world_desc)
        return _get_log()

    except Exception:
        log(f"INTERNAL EXCEPTION:\n{traceback.format_exc()}")
        return _get_log()


#
# Helper functions
#

def _tool_prefix():
    success = _initialize_instance()
    if not success:
        return False, None

    _initialize_namespace()

    success, world_desc = _initialize_actors()
    if not success:
        return False, None

    _get_image_data(world_desc=world_desc, key="before_execute")
    _save_images(world_desc=world_desc, key="before_execute")
    _update_exec_namespace(world_desc=world_desc, key="before_execute")

    return True, world_desc


def _tool_suffix(world_desc):
    _get_image_data(world_desc=world_desc, key="after_execute")
    _save_images(world_desc=world_desc, key="after_execute")
    _update_exec_namespace(world_desc=world_desc, key="after_execute")

    _terminate_actors(world_desc=world_desc)
    _log_status() # call before _terminate_instance() because _log_status() needs a valid instance
    _terminate_instance()


def _initialize_instance():
    global _instance, _game, _editor, _world_descs, _exec_namespace

    # if a previous tool call failed before reaching _tool_suffix(), it will not have terminated its instance
    if _instance is not None:
        log("Terminating instance from previous tool call...")
        _terminate_instance()

    config = spear.get_config()
    config.defrost()
    config.SPEAR.CLIENT.INTERNAL_TIMEOUT_SECONDS = 3600.0
    config.SPEAR.CLIENT.SUPPRESS_DEFAULT_LOGGING = True # need to disable default logging to reserve stdout for MCP communication
    config.freeze()
    _instance = spear.Instance(config=config)
    log("Instance created.")

    # register all worlds in case a previous session was interrupted inside an invalidate() block, see Instance.get_game()
    with _instance.begin_frame():
        pass
    with _instance.end_frame():
        _instance.world_registry_service.register_worlds()
        world_descs = _instance.world_registry_service.get_world_descs()
    editor_available = any(desc.is_editor_world for desc in world_descs.values())
    game_available = any(desc.is_game_world for desc in world_descs.values())

    if not editor_available and not game_available:
        log("ERROR: No editor or game available.")
        return False

    # detect world changes and invalidate agent variables if needed
    if _world_descs is not None:
        world_changed = False
        if set(world_descs.keys()) != set(_world_descs.keys()):
            world_changed = True
        else:
            for name in world_descs:
                if world_descs[name].world_id != _world_descs[name].world_id:
                    world_changed = True
                    break
        if world_changed:
            log("World state changed since last call. Clearing agent variables.")
            _exec_namespace.clear()
    _world_descs = world_descs

    _game = None
    _editor = None

    if game_available:
        _game = _instance.get_game()
        log("Game obtained.")

    if editor_available:
        _editor = _instance.get_editor()
        log("Editor obtained.")

    return True


def _terminate_instance():
    global _instance, _game, _editor

    try:
        _instance.close()
    except Exception:
        log(f"ERROR: Failed to close instance:\n{traceback.format_exc()}")

    _instance = None
    _game = None
    _editor = None


def _initialize_namespace():

    exec(_exec_namespace_update_str)
    _exec_namespace["instance"] = _instance
    _exec_namespace["game"] = _game
    _exec_namespace["editor"] = _editor

    if _editor is not None:
        with _instance.begin_frame():
            _editor.python_service.execute_string(string=_exec_import_str)
            _editor.python_service.execute_string(string=_safe_import_func_str)
            _editor.python_service.execute_string(string=_exec_namespace_initialize_str_editor)
            _editor.python_service.execute_string(string=_exec_namespace_update_str_editor)
        with _instance.end_frame():
            pass


def _initialize_actors():

    if _game is not None:
        world_scoped_services = _game
    elif _editor is not None:
        world_scoped_services = _editor
    else:
        log("ERROR: No editor or game available.")
        return False, None

    world_desc = {"world_scoped_services": world_scoped_services, "viewport_desc": None, "camera_sensor": None, "camera_components": {}}

    with _instance.begin_frame():

        # Find and remove leaked actors that we created previously. Note that in case of a leak, the
        # components we find here are new UnrealObject objects, so there is no need to call terminate_sp_funcs().
        # We therefore only call Terminate().

        for actor in world_scoped_services.unreal_service.find_actors_by_name(actor_name=_stable_name_camera_sensor, uclass="AActor"):
            for component_name in _camera_component_names.values():
                component = world_scoped_services.unreal_service.get_component_by_name(actor=actor, component_name=component_name, uclass="USpSceneCaptureComponent2D")
                component.Terminate()
            world_scoped_services.unreal_service.destroy_actor(actor=actor)

        # initialize segmentation service
        world_scoped_services.segmentation_service.initialize()

        # get viewport info
        viewport_desc = world_scoped_services.viewport_service.get_current_viewport_desc()
        world_desc["viewport_desc"] = viewport_desc

        # compute image dims
        viewport_size_x = viewport_desc["viewport_size_x"]
        viewport_size_y = viewport_desc["viewport_size_y"]
        if viewport_size_x >= viewport_size_y:
            image_width = _max_image_dim
            image_height = int(_max_image_dim * viewport_size_y / viewport_size_x)
        else:
            image_height = _max_image_dim
            image_width = int(_max_image_dim * viewport_size_x / viewport_size_y)

        # spawn camera sensor

        bp_cam_uclass = world_scoped_services.unreal_service.load_class(uclass="AActor", name="/SpContent/Blueprints/BP_CameraSensor.BP_CameraSensor_C")
        world_desc["camera_sensor"] = world_scoped_services.unreal_service.spawn_actor(uclass=bp_cam_uclass, spawn_parameters={"ObjectFlags": ["RF_Transient"], "bHideFromSceneOutliner": True})
        world_scoped_services.unreal_service.set_stable_name_for_actor(actor=world_desc["camera_sensor"], stable_name=_stable_name_camera_sensor)

        # get camera components
        world_desc["camera_components"] = { k: world_scoped_services.unreal_service.get_component_by_name(actor=world_desc["camera_sensor"], component_name=v, uclass="USpSceneCaptureComponent2D") for k, v in _camera_component_names.items() }

        # align camera with viewport and configure components
        world_scoped_services.viewport_service.align_camera_with_viewport(
            camera_sensor=world_desc["camera_sensor"],
            camera_components=list(world_desc["camera_components"].values()),
            viewport_desc=viewport_desc,
            widths=image_width,
            heights=image_height)

        # initialize camera components
        for component in world_desc["camera_components"].values():
            component.Initialize()
            component.initialize_sp_funcs()

    with _instance.end_frame():
        pass

    # needed in case the segmentation service is still loading its materials (advances a minimum of 4 frames)
    world_scoped_services.async_loading_service.wait_for_engine_idle()

    log(f"Actors initialized: {image_width}x{image_height} camera, {'perspective' if viewport_desc['is_perspective'] else 'orthographic'} projection.")

    return True, world_desc


def _terminate_actors(world_desc):

    world_scoped_services = world_desc["world_scoped_services"]

    with _instance.begin_frame():
        for component in world_desc["camera_components"].values():
            component.terminate_sp_funcs()
            component.Terminate()

        if world_desc["camera_sensor"] is not None:
            world_scoped_services.unreal_service.destroy_actor(actor=world_desc["camera_sensor"])

        world_scoped_services.segmentation_service.terminate()

    with _instance.end_frame():
        pass

    log("Actors terminated.")


def _get_image_data(world_desc, key):

    camera_components = world_desc["camera_components"]
    viewport_desc = world_desc["viewport_desc"]
    world_scoped_services = world_desc["world_scoped_services"]

    camera_location = viewport_desc["camera_location"]
    camera_rotation = viewport_desc["camera_rotation"]

    with _instance.begin_frame():
        pass
    with _instance.end_frame():
        raw_final_tone_curve_hdr = camera_components["final_tone_curve_hdr"].read_pixels()["arrays"]["data"].copy()
        raw_object_ids_uint8 = camera_components["object_ids_uint8"].read_pixels()["arrays"]["data"].copy()
        raw_sp_depth_meters = camera_components["sp_depth_meters"].read_pixels()["arrays"]["data"].copy()
        raw_sp_world_position = camera_components["sp_world_position"].read_pixels()["arrays"]["data"].copy()
        raw_world_normal = camera_components["world_normal"].read_pixels()["arrays"]["data"].copy()

        # get segmentation data via segmentation service
        segmentation_data = world_scoped_services.segmentation_service.get_segmentation_data(object_ids_bgra_uint8_image=raw_object_ids_uint8)
        segmentation_id_image = segmentation_data["id_image"]
        segmentation_id_descs = segmentation_data["id_descs"]

    # convert raw buffers to preferred formats

    final_tone_curve_hdr = raw_final_tone_curve_hdr # leave as native BGRA (no channel reorder; cv2 writes it directly)
    depth_meters = raw_sp_depth_meters[:,:,0].astype(np.float32)
    world_position = raw_sp_world_position[:,:,[0,1,2]].astype(np.float32)
    world_normal = raw_world_normal[:,:,[0,1,2]].astype(np.float32)

    # compute camera-space derived buffers

    R_world_from_unreal_camera = spear.math.to_numpy_matrix_from_spear_rotator(spear_rotator=camera_rotation, as_matrix=True)
    R_unreal_camera_from_world = R_world_from_unreal_camera.T
    M_hypersim_camera_from_world = _M_hypersim_camera_from_unreal_camera*R_unreal_camera_from_world

    h, w = world_normal.shape[:2]

    M_world_normals = np.matrix(world_normal.reshape(-1, 3)).T
    M_hypersim_camera_normals = M_hypersim_camera_from_world*M_world_normals
    camera_normal = M_hypersim_camera_normals.T.A.reshape(h, w, 3).astype(np.float32)

    t_camera_location = spear.math.to_numpy_array_from_spear_vector(spear_vector=camera_location, as_matrix=True)
    M_world_positions = np.matrix(world_position.reshape(-1, 3)).T
    M_hypersim_camera_positions = M_hypersim_camera_from_world*(M_world_positions - t_camera_location)
    camera_position = M_hypersim_camera_positions.T.A.reshape(h, w, 3).astype(np.float32)

    # store image data in world_desc[key]

    world_desc[key] = {
        "final_tone_curve_hdr": final_tone_curve_hdr,
        "depth_meters": depth_meters,
        "world_position": world_position,
        "world_normal": world_normal,
        "camera_normal": camera_normal,
        "camera_position": camera_position,
        "segmentation_id_image": segmentation_id_image,
        "segmentation_id_descs": segmentation_id_descs}

    log(f"Image data captured ({key}): {len(segmentation_id_descs)} segmentation descs.")


def _save_images(world_desc, key):

    save_dir = spear.path.realpath(_save_dir, key)
    os.makedirs(save_dir, exist_ok=True)

    data = world_desc[key]
    final_tone_curve_hdr = data["final_tone_curve_hdr"]
    depth_meters = data["depth_meters"]
    camera_normal = data["camera_normal"]
    camera_position = data["camera_position"]
    segmentation_id_image = data["segmentation_id_image"]
    segmentation_id_descs = data["segmentation_id_descs"]

    # final_tone_curve_hdr (native BGRA -> BGR, dropping alpha)
    cv2.imwrite(spear.path.realpath(save_dir, "final_tone_curve_hdr.png"), final_tone_curve_hdr[:, :, [0,1,2]])

    # depth_meters: normalize to a max depth range of 7.5 meters, then colorize
    depth_normalized = spear.image.normalize(data=depth_meters, min=0.0, max=7.5)
    cv2.imwrite(spear.path.realpath(save_dir, "depth_meters.png"), cv2.applyColorMap((depth_normalized * 255.0).astype(np.uint8), cv2.COLORMAP_VIRIDIS))

    # camera_normal (RGB in [0, 1] -> BGR uint8)
    camera_normal_image = spear.image.normalize(data=camera_normal, min=-1.0, max=1.0)
    cv2.imwrite(spear.path.realpath(save_dir, "camera_normal.png"), (camera_normal_image * 255.0).astype(np.uint8)[:, :, [2,1,0]])

    # camera_position: per-channel median -> 0.5 (middle grey), uniform K = min(2 * max_channel_abs_dev, 750)
    finite_all_mask = np.all(np.isfinite(camera_position), axis=2)
    finite_pixels = camera_position[finite_all_mask]
    median = np.median(finite_pixels, axis=0)
    K = min(float(2.0 * np.abs(finite_pixels - median).max(axis=0).max()), 750.0)
    camera_position_image = np.clip((camera_position - median) / K + 0.5, 0.0, 1.0)
    cv2.imwrite(spear.path.realpath(save_dir, "camera_position.png"), (camera_position_image * 255.0).astype(np.uint8)[:, :, [2,1,0]])

    # segmentation: random HSV colors per ID, index 0 = black (RGB in [0, 1] -> BGR uint8)
    segmentation_colors = np.zeros((len(segmentation_id_descs), 3))
    for i in range(1, len(segmentation_id_descs)):
        segmentation_colors[i] = np.array(colorsys.hsv_to_rgb(np.random.uniform(), 0.8, 1.0))
    segmentation_image = segmentation_colors[segmentation_id_image]
    cv2.imwrite(spear.path.realpath(save_dir, "segmentation_colors.png"), (segmentation_image * 255.0).astype(np.uint8)[:, :, [2,1,0]])


def _update_exec_namespace(world_desc, key):
    global _before_execute_populated, _after_execute_populated

    _exec_namespace["viewport_desc"] = world_desc["viewport_desc"]
    _exec_namespace[key] = world_desc[key]

    if key == "before_execute":
        _before_execute_populated = True
    elif key == "after_execute":
        _after_execute_populated = True
    else:
        assert False


def _validate_code(code):

    try:
        tree = ast.parse(code)
    except SyntaxError as e:
        log(f"ERROR: SyntaxError: {e}")
        return False

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            log(f"ERROR: Import statement not allowed: import {', '.join(alias.name for alias in node.names)}")
            return False
        if isinstance(node, ast.ImportFrom):
            log(f"ERROR: Import statement not allowed: from {node.module} import ...")
            return False
        if isinstance(node, ast.Name) and node.id in _banned_names:
            log(f"ERROR: Name not allowed: {node.id}")
            return False
        if isinstance(node, ast.Attribute) and node.attr in _banned_names:
            log(f"ERROR: Attribute access not allowed: .{node.attr}")
            return False

    return True


def _log_status():

    log(f"Instance: {'not ' if _instance is None else ''}available.")

    if _instance is None:
        return

    frame_state = _instance._engine_service._frame_state
    if frame_state != "idle":
        log(f'ERROR: Unexpected frame state: "{frame_state}".')

    if _game is None and _editor is None:
        log("ERROR: No editor or game available.")
    else:
        log(f"Game: {'not ' if _game is None else ''}available.")
        log(f"Editor: {'not ' if _editor is None else ''}available.")

    # available namespace variables
    names = [ name for name in _exec_namespace_names if name in _exec_namespace ]
    log(f"Available variables: {', '.join(names)}")

    for key, populated in [("before_execute", _before_execute_populated), ("after_execute", _after_execute_populated)]:
        state = "up-to-date" if populated else "stale"
        log(f"Available images: {_save_dir}/{key}/*.png ({state})")


#
# Logging
#

_log_lines = []
_log_file = spear.path.realpath(_save_dir, "mcp_server.log")
_log_file_prev = spear.path.realpath(_save_dir, "mcp_server.prev.log")

def rotate_log_file():
    os.makedirs(os.path.dirname(_log_file), exist_ok=True)
    if os.path.exists(_log_file_prev):
        os.remove(_log_file_prev)
    if os.path.exists(_log_file):
        os.rename(_log_file, _log_file_prev)
        log(f"Rotated previous log file to: {_log_file_prev}")

def log(*args):
    caller_frame = inspect.currentframe().f_back
    filename = os.path.basename(caller_frame.f_code.co_filename)
    lineno = f"{caller_frame.f_lineno:04}"
    message = f"[spear-mcp | {filename}:{lineno}] " + "".join([str(arg) for arg in args])
    _log_lines.append(message)
    with open(_log_file, "a") as f:
        f.write(message + "\n")

def _get_log():
    result = "\n".join(_log_lines)
    _log_lines.clear()
    return result


#
# Main
#

if __name__ == "__main__":

    # need to disable default logging because we use transport="stdio" in our MCP server,
    # and therefore stdout in this process should be reserved for MCP communication
    spear.register_log_func(func=log)
    spear.set_default_log_enabled(enabled=False)

    rotate_log_file()

    log("Server starting...")
    try:
        _mcp.run(transport="stdio")
    except Exception:
        log(f"INTERNAL EXCEPTION:\n{traceback.format_exc()}")
        raise
    finally:
        spear.set_default_log_enabled(enabled=True)
        spear.unregister_log_func(func=log)
