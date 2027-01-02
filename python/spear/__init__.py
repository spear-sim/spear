#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

__version__ = "v1.2.0+ue58"

#
# Sometimes spear_ext is unavailable. For example, it can't be installed in the UE Python environment because
# UE doesn't ship with CPython headers. Additionally, the build script that installs spear_ext depends on the
# spear package for logging, so spear_ext will also be unavailable the first time this build script runs. So
# spear_ext needs to be conditionally imported, and we provide a spear.__can_import_spear_ext__ variable that
# can be used for this purpose. We define similar variables for other modules that are not always be
# available.
#

try:
    import spear_ext
    __can_import_spear_ext__ = True
except ImportError:
    __can_import_spear_ext__ = False

try:
    import unreal
    __can_import_unreal__ = True
except ImportError:
    __can_import_unreal__ = False

try:
    import msgpackrpc
    __can_import_msgpackrpc__ = True
except ImportError:
    __can_import_msgpackrpc__ = False

assert __can_import_spear_ext__ + __can_import_unreal__ <= 1

#
# utils
#

# import a curated set of functions directly into the spear namespace
from .utils.config_utils import get_config
from .utils.func_utils import to_case_insensitive, to_case_sensitive, pprint
from .utils.func_utils import get_unreal_struct, get_unreal_class, get_unreal_object, get_scoped_console_variable
from .utils.func_utils import to_unreal_proxy, to_unreal_struct, to_unreal_class, to_unreal_object
from .utils.func_utils import to_handle, to_handle_from_string, to_long_string_from_handle, to_short_string_from_handle
from .utils.func_utils import to_shared, to_data_bundle, to_packed_arrays, to_packed_array, to_json_strings, to_json_string, to_scalar
from .utils.func_utils import to_data_bundle_dict, to_arrays, to_array, to_dicts, to_dict
from .utils.func_utils import to_script_expr, to_script_struct_expr, from_script_result
from .utils.log_utils import get_default_log_enabled, log, log_current_function, log_get_prefix, log_no_prefix, register_log_func, set_default_log_enabled, unregister_log_func
from .utils.system_utils import configure_system

# import a curated set of classes directly into the spear namespace
from .utils.func_utils import CallSyncEntryPointCaller, CaseInsensitiveDict, EditorCallSyncEntryPointCaller, Future, PropertyValue, Service, Shared

# import entire utils files into child namespaces
from .utils import image_utils as image
from .utils import json_utils as json
from .utils import lumen_utils as lumen
from .utils import math_utils as math
from .utils import path_utils as path
from .utils import server_utils as server
from .utils import tool_utils as tools

# conditional imports

if __can_import_spear_ext__:
    try:
        from spear_ext import SpFuncDataBundle, SpHandle, SpPackedArray, SpPropertyDesc
    except ImportError:
        log("WARNING: spear_ext is out of date, rebuild it with tools/install_python_extension.py...")
        __can_import_spear_ext__ = False

if __can_import_unreal__:
    from .utils.editor_utils import SpFuncDataBundle, SpHandle, SpPackedArray, SpPropertyDesc
    from .utils import editor_utils as editor

#
# services
#

# import a curated set of classes directly into the spear namespace
from .services.async_loading_service import AsyncLoadingService
from .services.class_default_object_service import ClassDefaultObjectService
from .services.console_service import ConsoleService
from .services.debug_service import DebugService
from .services.engine_service import EngineService
from .services.engine_globals_service import EngineGlobalsService
from .services.enhanced_input_service import EnhancedInputService
from .services.hit_proxy_service import HitProxyService
from .services.input_service import InputService
from .services.navigation_service import NavigationService
from .services.python_service import PythonService
from .services.rendering_quality_service import RenderingQualityService
from .services.segmentation_service import SegmentationService
from .services.shared_memory_service import SharedMemoryService
from .services.sp_func_service import SpFuncService
from .services.unreal_service import UnrealService
from .services.viewport_service import ViewportService, GameViewportService, EditorViewportService
from .services.world_registry_service import WorldRegistryService

#
# unreal_object
#

# import a curated set of classes directly into the spear namespace
from .unreal_object import UnrealStruct, UnrealClass, UnrealObject

#
# scoped_console_variable
#

# import a curated set of classes directly into the spear namespace
from .scoped_console_variable import ScopedConsoleVariable

#
# client
#

# import a curated set of classes directly into the spear namespace
from .client import Client

#
# launcher
#

# import a curated set of classes directly into the spear namespace
from .launcher import Launcher

#
# instance
#

# import a curated set of classes directly into the spear namespace
from .instance import Instance
