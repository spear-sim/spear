#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import collections
import numbers
import spear


#
# UnrealService sits above the EntryPointCaller types (see python/spear/utils/func_utils.py), and is responsible for
# converting between the types that the user's Python code works with and the types that UnrealService entry points
# accept and return. For args, UnrealService converts proxy types (i.e., UnrealStruct, UnrealClass, and UnrealObject)
# and other convenient representations of Unreal types (e.g., class names and "0x..." strings) to handles, and
# converts structured values (e.g., property values and function args) to JSON strings. For return values,
# UnrealService converts JSON strings to case-insensitive dicts, and converts handles to proxy types. Therefore, the
# user's Python code never needs to work with JSON strings directly, and only needs to work with handles if it
# requests them explicitly via the as_handle arg.
#
# Most UnrealService functions return values whose types are known from the entry point's signature (e.g.,
# get_class(...) always returns a UClass handle). These functions convert their return values via
# self.to_unreal_struct(...), self.to_unreal_class(...), and self.to_unreal_object(...). However, the return types of
# call_function(...) and get_property_value*(...) are only known at runtime, because they depend on which UFUNCTION is
# called or which property is accessed. Therefore, the corresponding entry points return spear.SpPropertyValue
# objects, which store a type_id along with a JSON-encoded value. call_function(...) and get_property_value*(...)
# decode each spear.SpPropertyValue into a spear.PropertyValue, and then convert it via self.to_unreal_proxy(...),
# which uses the type_id to decide whether to convert the value to a proxy type. The as_raw_dict and as_raw_value args
# return the spear.PropertyValue objects before this last step, so spear.to_unreal_proxy(...) is an independent layer
# on top of the entry point.
#
# UnrealService performs all of these return value conversions in the convert_func that it passes to the
# EntryPointCaller. Therefore, UnrealService doesn't need to handle Futures, because the EntryPointCaller decides
# whether to apply the convert_func immediately or when Future.get() is called (e.g., when a function is called via
# call_async). Functions that can return a result without calling an entry point pass their convert_func to
# entry_point_caller.to_result(...), so they behave consistently with functions that do.
#
# UnrealService follows the case-sensitivity and key-collision policy described in UnrealUtils.h. Dicts keyed by
# Unreal names (e.g., from find_functions_*_as_dict(...)) and dicts decoded from JSON are spear.CaseInsensitiveDicts.
# Dicts keyed by actor stable names (i.e., from find_actors_*_as_dict(...)) are plain dicts. Component dicts with
# include_actor_stable_name=True are spear.CaseInsensitiveDicts whose keys have the form "actor:component", where the
# actor part is compared case-sensitively, and the component part is compared case-insensitively.
#

class UnrealService(spear.Service):

    def __init__(self, entry_point_caller, sp_func_service, config, parent_service=None, create_children_services=True):
        assert sp_func_service.is_top_level_service()

        self._static_struct_descs = None
        self._static_class_descs = None
        self._static_struct_descs_by_name = None
        self._static_class_descs_by_name = None
        self._static_struct_descs_by_id = None
        self._static_class_descs_by_id = None

        # The static class descs above don't include function descs as a performance optimization, so we cache the
        # complete static class desc for each class (along with derived info that is expensive to compute from it)
        # lazily, the first time get_static_class_derived_info(...) is called for that class.
        self._static_class_derived_infos_by_id = None

        # do this after initializing local state
        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=None,
            config=config,
            parent_service=parent_service,
            create_children_services=create_children_services)

        # we need to account for the fact that we passed unreal_service=None above
        self.unreal_service = self.get_top_level_service()

    def create_child_service(self, entry_point_caller, sp_func_service=None, unreal_service=None, config=None):
        assert self.is_top_level_service() # this function should only be called from the top-level service
        return UnrealService(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            config=config,
            parent_service=self,
            create_children_services=False)

    def initialize(self, unreal_service=None):
        assert self.is_top_level_service() # this function should only be called on the top-level service

        # Take a snapshot of all the structs and classes that are loaded when UnrealService is initialized,
        # using data from an already initialized UnrealService instance if available. It is possible for
        # these caches to become stale, e.g., if a Blueprint type is loaded dynamically at runtime. In those
        # cases, call instance.rebuild() / game.rebuild() / editor.rebuild() / unreal_service.rebuild_cache()
        # to rebuild the caches, or pass in a UClass* handle obtained from, e.g., unreal_service.load_class(...)
        # when calling a function that expects a uclass. Passing a string is only possible (e.g., uclass="AActor")
        # if that class is present in these caches. Like all other names, class and struct names are looked up
        # case-insensitively. Analogous to UnrealUtils::toMap(...) on the C++ side, we omit all types whose names
        # collide case-insensitively from the by-name caches (e.g., two Blueprint types with the same asset name in
        # different content folders), so pass in a handle for those types instead.

        if unreal_service is None:
            if self._static_struct_descs is None:
                self._static_struct_descs = self.entry_point_caller.call_on_game_thread("get_static_struct_descs", None)
            if self._static_class_descs is None:
                self._static_class_descs = self.entry_point_caller.call_on_game_thread("get_static_class_descs", None)

            if self._static_struct_descs_by_name is None:
                counts = collections.Counter([ desc.name.lower() for desc in self._static_struct_descs ])
                self._static_struct_descs_by_name = spear.to_case_insensitive(obj={ desc.name: desc for desc in self._static_struct_descs if counts[desc.name.lower()] == 1 }) # case-insensitive comparison
            if self._static_class_descs_by_name is None:
                counts = collections.Counter([ desc.name.lower() for desc in self._static_class_descs ])
                self._static_class_descs_by_name = spear.to_case_insensitive(obj={ desc.name: desc for desc in self._static_class_descs if counts[desc.name.lower()] == 1 }) # case-insensitive comparison

            if self._static_struct_descs_by_id is None:
                self._static_struct_descs_by_id = { desc.static_struct: desc for desc in self._static_struct_descs }
            if self._static_class_descs_by_id is None:
                self._static_class_descs_by_id = { desc.static_class: desc for desc in self._static_class_descs }

            if self._static_class_derived_infos_by_id is None:
                self._static_class_derived_infos_by_id = {} # populated lazily in get_static_class_derived_info(...)

            # to_ustruct(...) and to_uclass(...) interpret strings that start with "0x" as pointers, so no struct or
            # class name can start with "0x"
            assert not any(desc.name.startswith("0x") for desc in self._static_struct_descs)
            assert not any(desc.name.startswith("0x") for desc in self._static_class_descs)

        else:
            self._static_struct_descs = unreal_service.get_static_struct_descs()
            self._static_class_descs = unreal_service.get_static_class_descs()
            self._static_struct_descs_by_name = unreal_service.get_static_struct_descs_by_name()
            self._static_class_descs_by_name = unreal_service.get_static_class_descs_by_name()
            self._static_struct_descs_by_id = unreal_service.get_static_struct_descs_by_id()
            self._static_class_descs_by_id = unreal_service.get_static_class_descs_by_id()
            self._static_class_derived_infos_by_id = unreal_service.get_static_class_derived_infos_by_id()

    def terminate(self):
        pass

    def rebuild_cache(self, unreal_service=None):
        assert self.is_top_level_service() # this function should only be called on the top-level service

        if unreal_service is None:
            self._static_struct_descs = None
            self._static_class_descs = None
            self._static_struct_descs_by_name = None
            self._static_class_descs_by_name = None
            self._static_struct_descs_by_id = None
            self._static_class_descs_by_id = None
            self._static_class_derived_infos_by_id = None

        self.initialize(unreal_service=unreal_service)

    #
    # Get static struct descs
    #

    def get_static_struct_desc(self, ustruct):
        ustruct = self.to_ustruct(ustruct=ustruct)
        return self.entry_point_caller.call_on_game_thread("get_static_struct_desc", None, ustruct)

    def get_static_class_desc(self, uclass):
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("get_static_class_desc", None, uclass)

    def get_static_class_derived_info(self, uclass):
        uclass = self.to_uclass(uclass=uclass)
        static_class_derived_infos = self.get_static_class_derived_infos_by_id()

        if uclass in static_class_derived_infos:
            return self.entry_point_caller.to_result(convert_func=None, obj=static_class_derived_infos[uclass])
        else:
            def convert_func(static_class_desc):
                # Function names are FNames, so we look them up case-insensitively. We store qualified_function_descs
                # separately instead of replacing static_class_desc.function_descs, because static_class_desc might be
                # a C++ object that would convert a CaseInsensitiveDict back to a std::map.
                qualified_function_descs = spear.to_case_insensitive(obj=static_class_desc.function_descs)
                unqualified_function_descs = spear.CaseInsensitiveDict() # build unqualified function name lookup; more-derived classes overwrite less-derived
                for class_id in static_class_desc.derived_to_base_classes[::-1]:
                    for function_desc in qualified_function_descs.values():
                        if function_desc.static_class == class_id:
                            unqualified_function_descs[function_desc.function_name] = function_desc
                static_class_derived_info = {
                    "static_class_desc": static_class_desc,
                    "qualified_function_descs": qualified_function_descs,
                    "unqualified_function_descs": unqualified_function_descs}
                static_class_derived_infos[uclass] = static_class_derived_info
                return static_class_derived_info

            return self.entry_point_caller.call_on_game_thread("get_static_class_desc", convert_func, uclass)

    #
    # Get engine subsystem
    #

    def get_engine_subsystem(self, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_engine_subsystem_by_class", convert_func, uclass)

    #
    # Get editor subsystem
    #

    def get_editor_subsystem(self, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_editor_subsystem_by_class", convert_func, uclass)

    #
    # Get subsystem
    #

    def get_subsystem(self, subsystem_provider_class_name, subsystem_uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        subsystem_uclass = self.to_uclass(uclass=subsystem_uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_subsystem_by_class", convert_func, subsystem_provider_class_name, self.get_world(), subsystem_uclass)

    #
    # Functions for static structs and classes and interfaces
    #

    def get_static_struct(self, ustruct, as_handle=None, as_unreal_struct=None):
        ustruct = self.to_ustruct(ustruct=ustruct) # if ustruct is a string, it must be in our cached dict
        convert_func = lambda result: self.to_unreal_struct(obj=result, as_handle=as_handle, as_unreal_struct=as_unreal_struct)
        return self.entry_point_caller.to_result(convert_func=convert_func, obj=ustruct)

    def find_static_structs(self, as_handle=None, as_unreal_struct=None):
        convert_func = lambda result: self.to_unreal_struct(obj=result, as_handle=as_handle, as_unreal_struct=as_unreal_struct)
        return self.entry_point_caller.call_on_game_thread("find_static_structs", convert_func)

    def find_static_structs_as_dict(self, include_path=False, as_handle=None, as_unreal_struct=None):
        convert_func = lambda result: spear.to_case_insensitive(obj=self.to_unreal_struct(obj=result, as_handle=as_handle, as_unreal_struct=as_unreal_struct), recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_static_structs_as_map", convert_func, include_path)

    def get_struct_flags(self, ustruct):
        ustruct = self.to_ustruct(ustruct=ustruct)
        return self.entry_point_caller.call_on_game_thread("get_struct_flags", None, ustruct)

    def find_static_classes(self, as_handle=None, as_unreal_class=None):
        convert_func = lambda result: self.to_unreal_class(obj=result, as_handle=as_handle, as_unreal_class=as_unreal_class)
        return self.entry_point_caller.call_on_game_thread("find_static_classes", convert_func)

    def find_static_classes_as_dict(self, include_path=False, as_handle=None, as_unreal_class=None):
        convert_func = lambda result: spear.to_case_insensitive(obj=self.to_unreal_class(obj=result, as_handle=as_handle, as_unreal_class=as_unreal_class), recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_static_classes_as_map", convert_func, include_path)

    def get_derived_classes(self, uclass, recursive=True, as_handle=None, as_unreal_class=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_class(obj=result, as_handle=as_handle, as_unreal_class=as_unreal_class)
        return self.entry_point_caller.call_on_game_thread("get_derived_classes", convert_func, uclass, recursive)

    def get_derived_classes_as_dict(self, uclass, recursive=True, include_path=False, as_handle=None, as_unreal_class=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: spear.to_case_insensitive(obj=self.to_unreal_class(obj=result, as_handle=as_handle, as_unreal_class=as_unreal_class), recursive=False)
        return self.entry_point_caller.call_on_game_thread("get_derived_classes_as_map", convert_func, uclass, recursive, include_path)

    def get_static_class(self, uclass, as_handle=None, as_unreal_class=None):
        if isinstance(uclass, bool):
            assert False
        convert_func = lambda result: self.to_unreal_class(obj=result, as_handle=as_handle, as_unreal_class=as_unreal_class)
        if isinstance(uclass, numbers.Integral):
            uclass = self.to_uclass(uclass=uclass)
            return self.entry_point_caller.to_result(convert_func=convert_func, obj=uclass)
        elif isinstance(uclass, str):
            # uclass might not be in our cached dict if it is an interface
            if uclass.startswith("0x") or uclass in self.get_static_class_descs_by_name():
                uclass = self.to_uclass(uclass=uclass)
                return self.entry_point_caller.to_result(convert_func=convert_func, obj=uclass)
            else:
                # the get_static_class entry point takes a string
                return self.entry_point_caller.call_on_game_thread("get_static_class", convert_func, uclass)
        elif isinstance(uclass, spear.SpHandle):
            uclass = self.to_uclass(uclass=uclass)
            return self.entry_point_caller.to_result(convert_func=convert_func, obj=uclass)
        else:
            assert False

    def get_super_class(self, uclass, as_handle=None, as_unreal_class=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_class(obj=result, as_handle=as_handle, as_unreal_class=as_unreal_class)
        return self.entry_point_caller.call_on_game_thread("get_super_class", convert_func, uclass)

    def get_class_flags(self, uclass):
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("get_class_flags", None, uclass)

    def get_default_object(self, uclass, create_if_needed=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_default_object", convert_func, uclass, create_if_needed)

    def get_class(self, uobject, as_handle=None, as_unreal_class=None):
        uobject = spear.to_handle(obj=uobject)
        convert_func = lambda result: self.to_unreal_class(obj=result, as_handle=as_handle, as_unreal_class=as_unreal_class)
        return self.entry_point_caller.call_on_game_thread("get_class", convert_func, uobject)

    #
    # Functions for getting C++ types as strings
    #

    def get_type_for_struct_as_string(self, ustruct):
        ustruct = self.to_ustruct(ustruct=ustruct)
        return self.entry_point_caller.call_on_game_thread("get_type_for_struct_as_string", None, ustruct)

    def get_type_for_class_as_string(self, uclass):
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("get_type_for_struct_as_string", None, uclass) # UClass inherits from UStruct, so we use the _for_struct entry point

    def get_type_for_property_as_string(self, prop):
        prop = spear.to_handle(obj=prop)
        return self.entry_point_caller.call_on_game_thread("get_type_for_property_as_string", None, prop)

    #
    # Find functions
    #

    def find_functions(self, uclass, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("find_functions", None, uclass, field_iteration_flags)

    def find_functions_as_dict(self, uclass, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: spear.to_case_insensitive(obj=result, recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_functions_as_map", convert_func, uclass, field_iteration_flags)

    def find_functions_by_name(self, uclass, function_name, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("find_functions_by_name", None, uclass, function_name, field_iteration_flags)

    def find_functions_by_flags_any(self, uclass, function_flags, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("find_functions_by_flags_any", None, uclass, function_flags, field_iteration_flags)

    def find_functions_by_flags_all(self, uclass, function_flags, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("find_functions_by_flags_all", None, uclass, function_flags, field_iteration_flags)

    def find_functions_by_name_as_dict(self, uclass, function_name, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: spear.to_case_insensitive(obj=result, recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_functions_by_name_as_map", convert_func, uclass, function_name, field_iteration_flags)

    def find_functions_by_flags_any_as_dict(self, uclass, function_flags, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: spear.to_case_insensitive(obj=result, recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_functions_by_flags_any_as_map", convert_func, uclass, function_flags, field_iteration_flags)

    def find_functions_by_flags_all_as_dict(self, uclass, function_flags, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: spear.to_case_insensitive(obj=result, recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_functions_by_flags_all_as_map", convert_func, uclass, function_flags, field_iteration_flags)

    def find_function_by_name(self, uclass, function_name, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("find_function_by_name", None, uclass, function_name, field_iteration_flags)

    def find_function_by_flags_any(self, uclass, function_flags, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("find_function_by_flags_any", None, uclass, function_flags, field_iteration_flags)

    def find_function_by_flags_all(self, uclass, function_flags, field_iteration_flags=None):
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        uclass = self.to_uclass(uclass=uclass)
        return self.entry_point_caller.call_on_game_thread("find_function_by_flags_all", None, uclass, function_flags, field_iteration_flags)

    def get_function_flags(self, ufunction):
        ufunction = spear.to_handle(obj=ufunction)
        return self.entry_point_caller.call_on_game_thread("get_function_flags", None, ufunction)

    #
    # Interface for calling functions. Most users shouldn't need to call call_function(...) directly, and
    # should instead use the higher-level interface provided by UnrealObject.
    #

    def call_function(self, uobject=None, uclass=None, ufunction=None, args=None, world_context_object="WorldContextObject", as_raw_dict=None, as_dict=None, as_value=None, as_handle=None, as_unreal_struct=None, as_unreal_class=None, as_unreal_object=None, with_sp_funcs=None):
        assert uobject is not None or uclass is not None
        assert ufunction is not None

        if uobject is not None:
            assert uclass is None
        if uclass is not None:
            assert uobject is None

        if as_raw_dict is not None:
            assert as_raw_dict
            assert as_dict is None
            assert as_value is None
            assert as_handle is None
            assert as_unreal_struct is None
            assert as_unreal_class is None
            assert as_unreal_object is None
            assert with_sp_funcs is None
        elif as_dict is not None:
            assert as_dict
            assert as_value is None
            assert as_handle is None
            assert as_unreal_struct is None
            assert as_unreal_class is None
            assert as_unreal_object is None
            assert with_sp_funcs is None

        args = args if args is not None else {}
        uobject = uobject if uobject is not None else 0
        uclass = uclass if uclass is not None else 0

        uobject = spear.to_handle(obj=uobject)
        uclass = self.to_uclass(uclass=uclass)
        ufunction = spear.to_handle(obj=ufunction)
        args = spear.to_json_strings(objs=args)

        def convert_func(result):

            # result is a dict containing the return value and any out args, where each value in result is a spear.SpPropertyValue object whose value is encoded as a JSON string

            # convert each spear.SpPropertyValue into a spear.PropertyValue whose value is the decoded JSON value, with any nested dicts converted to case-insensitive dicts
            result = { k: spear.PropertyValue(value=spear.to_case_insensitive(obj=spear.to_dict(json_string=v.value)), type_id=v.type_id) for k, v in result.items() }

            # convert the outer dict into a case-insensitive dict, note that we don't need to pass in recursive=False because to_case_insensitive(...) doesn't recurse into spear.PropertyValue objects
            result = spear.to_case_insensitive(obj=result)

            # returns a case-insensitive dictionary where each value is a spear.PropertyValue, useful for debugging
            if as_raw_dict is not None:
                return result

            # returns a case-insensitive dictionary where each value is the spear.PropertyValue's value, useful when accessing out args
            elif as_dict is not None:
                return spear.to_case_insensitive(obj={ k: v.value for k, v in result.items() }, recursive=False)

            # converts the "ReturnValue" spear.PropertyValue based on a set of traits flags and the spear.PropertyValue type information, useful in most cases
            elif "ReturnValue" in result:
                return self.to_unreal_proxy(
                    property_value=result["ReturnValue"],
                    as_value=as_value,
                    as_handle=as_handle,
                    as_unreal_struct=as_unreal_struct,
                    as_unreal_class=as_unreal_class,
                    as_unreal_object=as_unreal_object,
                    with_sp_funcs=with_sp_funcs)

            # void UFUNCTIONS do not return a "ReturnValue" entry, so return None in these cases
            else:
                assert as_value is None
                assert as_handle is None
                assert as_unreal_struct is None
                assert as_unreal_class is None
                assert as_unreal_object is None
                assert with_sp_funcs is None
                return None

        return self.entry_point_caller.call_on_game_thread("call_function", convert_func, self.get_world(), uobject, uclass, ufunction, args, world_context_object)

    #
    # Find properties
    #

    def find_properties(self, ustruct, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        return self.entry_point_caller.call_on_game_thread("find_properties", None, ustruct, field_iteration_flags)

    def find_properties_as_dict(self, ustruct, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        convert_func = lambda result: spear.to_case_insensitive(obj=result, recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_properties_as_map", convert_func, ustruct, field_iteration_flags)

    def find_properties_by_name(self, ustruct, property_name, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        return self.entry_point_caller.call_on_game_thread("find_properties_by_name", None, ustruct, property_name, field_iteration_flags)

    def find_properties_by_flags_any(self, ustruct, property_flags, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        return self.entry_point_caller.call_on_game_thread("find_properties_by_flags_any", None, ustruct, property_flags, field_iteration_flags)

    def find_properties_by_flags_all(self, ustruct, property_flags, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        return self.entry_point_caller.call_on_game_thread("find_properties_by_flags_all", None, ustruct, property_flags, field_iteration_flags)

    def find_properties_by_name_as_dict(self, ustruct, property_name, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        convert_func = lambda result: spear.to_case_insensitive(obj=result, recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_properties_by_name_as_map", convert_func, ustruct, property_name, field_iteration_flags)

    def find_properties_by_flags_any_as_dict(self, ustruct, property_flags, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        convert_func = lambda result: spear.to_case_insensitive(obj=result, recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_properties_by_flags_any_as_map", convert_func, ustruct, property_flags, field_iteration_flags)

    def find_properties_by_flags_all_as_dict(self, ustruct, property_flags, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        convert_func = lambda result: spear.to_case_insensitive(obj=result, recursive=False)
        return self.entry_point_caller.call_on_game_thread("find_properties_by_flags_all_as_map", convert_func, ustruct, property_flags, field_iteration_flags)

    def find_property_by_name(self, ustruct, property_name, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        return self.entry_point_caller.call_on_game_thread("find_property_by_name", None, ustruct, property_name, field_iteration_flags)

    def find_property_by_flags_any(self, ustruct, property_flags, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        return self.entry_point_caller.call_on_game_thread("find_property_by_flags_any", None, ustruct, property_flags, field_iteration_flags)

    def find_property_by_flags_all(self, ustruct, property_flags, field_iteration_flags=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        field_iteration_flags = field_iteration_flags if field_iteration_flags is not None else ["Default"]
        return self.entry_point_caller.call_on_game_thread("find_property_by_flags_all", None, ustruct, property_flags, field_iteration_flags)

    def get_property_flags(self, prop):
        prop = spear.to_handle(obj=prop)
        return self.entry_point_caller.call_on_game_thread("get_property_flags", None, prop)

    #
    # Get and set multiple object properties
    #

    def get_properties_for_object(self, uobject, check_property_flags=None, skip_property_flags=None, force_no_skip=False):
        if force_no_skip:
            assert skip_property_flags is None # skip_property_flags is ignored if force_no_skip is True
        uobject = spear.to_handle(obj=uobject)
        check_property_flags = check_property_flags if check_property_flags is not None else ["CPF_None"]
        skip_property_flags = skip_property_flags if skip_property_flags is not None else ["CPF_Deprecated", "CPF_Transient"]
        convert_func = lambda result: spear.to_case_insensitive(obj=spear.to_dict(json_string=result))
        return self.entry_point_caller.call_on_game_thread("get_properties_for_object_as_string", convert_func, uobject, check_property_flags, skip_property_flags, force_no_skip)

    def get_properties_for_struct(self, value_ptr, ustruct, check_property_flags=None, skip_property_flags=None, force_no_skip=False):
        value_ptr = spear.to_handle(obj=value_ptr)
        if force_no_skip:
            assert skip_property_flags is None # skip_property_flags is ignored if force_no_skip is True
        ustruct = self.to_ustruct(ustruct=ustruct)
        check_property_flags = check_property_flags if check_property_flags is not None else ["CPF_None"]
        skip_property_flags = skip_property_flags if skip_property_flags is not None else ["CPF_Deprecated", "CPF_Transient"]
        convert_func = lambda result: spear.to_case_insensitive(obj=spear.to_dict(json_string=result))
        return self.entry_point_caller.call_on_game_thread("get_properties_for_struct_as_string", convert_func, value_ptr, ustruct, check_property_flags, skip_property_flags, force_no_skip)

    def get_properties_for_class(self, value_ptr, uclass, check_property_flags=None, skip_property_flags=None, force_no_skip=False):
        value_ptr = spear.to_handle(obj=value_ptr)
        if force_no_skip:
            assert skip_property_flags is None # skip_property_flags is ignored if force_no_skip is True
        uclass = self.to_uclass(uclass=uclass)
        check_property_flags = check_property_flags if check_property_flags is not None else ["CPF_None"]
        skip_property_flags = skip_property_flags if skip_property_flags is not None else ["CPF_Deprecated", "CPF_Transient"]
        convert_func = lambda result: spear.to_case_insensitive(obj=spear.to_dict(json_string=result))
        return self.entry_point_caller.call_on_game_thread("get_properties_for_struct_as_string", convert_func, value_ptr, uclass, check_property_flags, skip_property_flags, force_no_skip) # UClass inherits from UStruct, so we use the _for_struct entry point

    def set_properties_for_object(self, uobject, properties, notify_editor=False, check_property_flags=None, skip_property_flags=None, force_no_skip=False):
        if force_no_skip:
            assert skip_property_flags is None # skip_property_flags is ignored if force_no_skip is True
        uobject = spear.to_handle(obj=uobject)
        properties = spear.to_json_string(obj=properties)
        check_property_flags = check_property_flags if check_property_flags is not None else ["CPF_None"]
        skip_property_flags = skip_property_flags if skip_property_flags is not None else ["CPF_Deprecated", "CPF_Transient"]
        return self.entry_point_caller.call_on_game_thread("set_properties_for_object_from_string", None, uobject, properties, notify_editor, check_property_flags, skip_property_flags, force_no_skip)

    def set_properties_for_struct(self, value_ptr, ustruct, properties, notify_object=0, check_property_flags=None, skip_property_flags=None, force_no_skip=False):
        value_ptr = spear.to_handle(obj=value_ptr)
        if force_no_skip:
            assert skip_property_flags is None # skip_property_flags is ignored if force_no_skip is True
        ustruct = self.to_ustruct(ustruct=ustruct)
        properties = spear.to_json_string(obj=properties)
        notify_object = spear.to_handle(obj=notify_object)
        check_property_flags = check_property_flags if check_property_flags is not None else ["CPF_None"]
        skip_property_flags = skip_property_flags if skip_property_flags is not None else ["CPF_Deprecated", "CPF_Transient"]
        return self.entry_point_caller.call_on_game_thread("set_properties_for_struct_from_string", None, value_ptr, ustruct, properties, notify_object, check_property_flags, skip_property_flags, force_no_skip)

    def set_properties_for_class(self, value_ptr, uclass, properties, notify_object=0, check_property_flags=None, skip_property_flags=None, force_no_skip=False):
        value_ptr = spear.to_handle(obj=value_ptr)
        if force_no_skip:
            assert skip_property_flags is None # skip_property_flags is ignored if force_no_skip is True
        uclass = self.to_uclass(uclass=uclass)
        properties = spear.to_json_string(obj=properties)
        notify_object = spear.to_handle(obj=notify_object)
        check_property_flags = check_property_flags if check_property_flags is not None else ["CPF_None"]
        skip_property_flags = skip_property_flags if skip_property_flags is not None else ["CPF_Deprecated", "CPF_Transient"]
        return self.entry_point_caller.call_on_game_thread("set_properties_for_struct_from_string", None, value_ptr, uclass, properties, notify_object, check_property_flags, skip_property_flags, force_no_skip) # UClass inherits from UStruct, so we use the _for_struct entry point

    #
    # Get and set individual property values using property descs
    #

    def resolve_property_for_object(self, uobject, property_name):
        uobject = spear.to_handle(obj=uobject)
        return self.entry_point_caller.call_on_game_thread("resolve_property_for_object_from_string", None, uobject, property_name)

    def resolve_property_for_struct(self, value_ptr, ustruct, property_name, notify_object=0, parent=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        value_ptr = spear.to_handle(obj=value_ptr)
        notify_object = spear.to_handle(obj=notify_object)
        if notify_object.ptr != 0:
            assert parent is None # notify_object is only valid without a parent; a non-default parent supplies its own notify object
        if parent is not None:
            assert notify_object.ptr == 0 # a non-default parent supplies its own notify object
        parent = parent if parent is not None else spear.SpPropertyDesc()
        return self.entry_point_caller.call_on_game_thread("resolve_property_for_struct_from_string", None, value_ptr, ustruct, property_name, notify_object, parent)

    def resolve_property_for_property_desc(self, property_desc, property_name):
        return self.entry_point_caller.call_on_game_thread("resolve_property_for_property_desc_from_string", None, property_desc, property_name)

    def get_property_value(self, property_desc, as_raw_value=None, as_value=None, as_handle=None, as_unreal_struct=None, as_unreal_class=None, as_unreal_object=None, with_sp_funcs=None):
        if as_raw_value is not None:
            assert as_raw_value
            assert as_value is None
            assert as_handle is None
            assert as_unreal_struct is None
            assert as_unreal_class is None
            assert as_unreal_object is None
            assert with_sp_funcs is None

        def convert_func(result):

            # result is a spear.SpPropertyValue object whose value is encoded as a JSON string, so convert it into a spear.PropertyValue whose value is the decoded JSON value, with any nested dicts converted to case-insensitive dicts
            result = spear.PropertyValue(value=spear.to_case_insensitive(obj=spear.to_dict(json_string=result.value)), type_id=result.type_id)

            # returns a spear.PropertyValue, useful for debugging
            if as_raw_value is not None:
                return result

            # converts the spear.PropertyValue based on a set of traits flags and the spear.PropertyValue type information, useful in most cases
            else:
                return self.to_unreal_proxy(
                    property_value=result,
                    as_value=as_value,
                    as_handle=as_handle,
                    as_unreal_struct=as_unreal_struct,
                    as_unreal_class=as_unreal_class,
                    as_unreal_object=as_unreal_object,
                    with_sp_funcs=with_sp_funcs)

        return self.entry_point_caller.call_on_game_thread("get_property_value_as_string", convert_func, property_desc)

    def set_property_value(self, property_desc, property_value, notify_editor=False):
        property_value = spear.to_json_string(obj=property_value)
        return self.entry_point_caller.call_on_game_thread("set_property_value_from_string", None, property_desc, property_value, notify_editor)

    #
    # Get and set individual property values using string names
    #

    def get_property_value_for_object(self, uobject, property_name, as_raw_value=None, as_value=None, as_handle=None, as_unreal_struct=None, as_unreal_class=None, as_unreal_object=None, with_sp_funcs=None):
        if as_raw_value is not None:
            assert as_raw_value
            assert as_value is None
            assert as_handle is None
            assert as_unreal_struct is None
            assert as_unreal_class is None
            assert as_unreal_object is None
            assert with_sp_funcs is None

        uobject = spear.to_handle(obj=uobject)

        def convert_func(result):

            # result is a spear.SpPropertyValue object whose value is encoded as a JSON string, so convert it into a spear.PropertyValue whose value is the decoded JSON value, with any nested dicts converted to case-insensitive dicts
            result = spear.PropertyValue(value=spear.to_case_insensitive(obj=spear.to_dict(json_string=result.value)), type_id=result.type_id)

            # returns a spear.PropertyValue, useful for debugging
            if as_raw_value is not None:
                return result

            # converts the spear.PropertyValue based on a set of traits flags and the spear.PropertyValue type information, useful in most cases
            else:
                return self.to_unreal_proxy(
                    property_value=result,
                    as_value=as_value,
                    as_handle=as_handle,
                    as_unreal_struct=as_unreal_struct,
                    as_unreal_class=as_unreal_class,
                    as_unreal_object=as_unreal_object,
                    with_sp_funcs=with_sp_funcs)

        return self.entry_point_caller.call_on_game_thread("get_property_value_for_object_as_string", convert_func, uobject, property_name)

    def get_property_value_for_struct(self, value_ptr, ustruct, property_name, as_raw_value=None, as_value=None, as_handle=None, as_unreal_struct=None, as_unreal_class=None, as_unreal_object=None, with_sp_funcs=None):
        if as_raw_value is not None:
            assert as_raw_value
            assert as_value is None
            assert as_handle is None
            assert as_unreal_struct is None
            assert as_unreal_class is None
            assert as_unreal_object is None
            assert with_sp_funcs is None

        value_ptr = spear.to_handle(obj=value_ptr)
        ustruct = self.to_ustruct(ustruct=ustruct)

        def convert_func(result):

            # result is a spear.SpPropertyValue object whose value is encoded as a JSON string, so convert it into a spear.PropertyValue whose value is the decoded JSON value, with any nested dicts converted to case-insensitive dicts
            result = spear.PropertyValue(value=spear.to_case_insensitive(obj=spear.to_dict(json_string=result.value)), type_id=result.type_id)

            # returns a spear.PropertyValue, useful for debugging
            if as_raw_value is not None:
                return result

            # converts the spear.PropertyValue based on a set of traits flags and the spear.PropertyValue type information, useful in most cases
            else:
                return self.to_unreal_proxy(
                    property_value=result,
                    as_value=as_value,
                    as_handle=as_handle,
                    as_unreal_struct=as_unreal_struct,
                    as_unreal_class=as_unreal_class,
                    as_unreal_object=as_unreal_object,
                    with_sp_funcs=with_sp_funcs)

        return self.entry_point_caller.call_on_game_thread("get_property_value_for_struct_as_string", convert_func, value_ptr, ustruct, property_name)

    def get_property_value_for_class(self, value_ptr, uclass, property_name, as_raw_value=None, as_value=None, as_handle=None, as_unreal_struct=None, as_unreal_class=None, as_unreal_object=None, with_sp_funcs=None):
        if as_raw_value is not None:
            assert as_raw_value
            assert as_value is None
            assert as_handle is None
            assert as_unreal_struct is None
            assert as_unreal_class is None
            assert as_unreal_object is None
            assert with_sp_funcs is None

        value_ptr = spear.to_handle(obj=value_ptr)
        uclass = self.to_uclass(uclass=uclass)

        def convert_func(result):

            # result is a spear.SpPropertyValue object whose value is encoded as a JSON string, so convert it into a spear.PropertyValue whose value is the decoded JSON value, with any nested dicts converted to case-insensitive dicts
            result = spear.PropertyValue(value=spear.to_case_insensitive(obj=spear.to_dict(json_string=result.value)), type_id=result.type_id)

            # returns a spear.PropertyValue, useful for debugging
            if as_raw_value is not None:
                return result

            # converts the spear.PropertyValue based on a set of traits flags and the spear.PropertyValue type information, useful in most cases
            else:
                return self.to_unreal_proxy(
                    property_value=result,
                    as_value=as_value,
                    as_handle=as_handle,
                    as_unreal_struct=as_unreal_struct,
                    as_unreal_class=as_unreal_class,
                    as_unreal_object=as_unreal_object,
                    with_sp_funcs=with_sp_funcs)

        return self.entry_point_caller.call_on_game_thread("get_property_value_for_struct_as_string", convert_func, value_ptr, uclass, property_name) # UClass inherits from UStruct, so we use the _for_struct entry point

    def set_property_value_for_object(self, uobject, property_name, property_value, notify_editor=False):
        uobject = spear.to_handle(obj=uobject)
        property_value = spear.to_json_string(obj=property_value)
        return self.entry_point_caller.call_on_game_thread("set_property_value_for_object_from_string", None, uobject, property_name, property_value, notify_editor)

    def set_property_value_for_struct(self, value_ptr, ustruct, property_name, property_value, notify_object=0, parent=None):
        ustruct = self.to_ustruct(ustruct=ustruct)
        value_ptr = spear.to_handle(obj=value_ptr)
        notify_object = spear.to_handle(obj=notify_object)
        if notify_object.ptr != 0:
            assert parent is None # notify_object is only valid without a parent; a non-default parent supplies its own notify object
        if parent is not None:
            assert notify_object.ptr == 0 # a non-default parent supplies its own notify object
        property_value = spear.to_json_string(obj=property_value)
        parent = parent if parent is not None else spear.SpPropertyDesc()
        return self.entry_point_caller.call_on_game_thread("set_property_value_for_struct_from_string", None, value_ptr, ustruct, property_name, property_value, notify_object, parent)

    def set_property_value_for_class(self, value_ptr, uclass, property_name, property_value, notify_object=0, parent=None):
        value_ptr = spear.to_handle(obj=value_ptr)
        notify_object = spear.to_handle(obj=notify_object)
        if notify_object.ptr != 0:
            assert parent is None # notify_object is only valid without a parent; a non-default parent supplies its own notify object
        if parent is not None:
            assert notify_object.ptr == 0 # a non-default parent supplies its own notify object
        uclass = self.to_uclass(uclass=uclass)
        property_value = spear.to_json_string(obj=property_value)
        parent = parent if parent is not None else spear.SpPropertyDesc()
        return self.entry_point_caller.call_on_game_thread("set_property_value_for_struct_from_string", None, value_ptr, uclass, property_name, property_value, notify_object, parent) # UClass inherits from UStruct, so we use the _for_struct entry point

    #
    # Property notification interface
    #

    def supports_edit_change_notify(self, property_desc):
        return self.entry_point_caller.call_on_game_thread("supports_edit_change_notify", None, property_desc)

    def pre_edit_change(self, uobject, prop=0):
        uobject = spear.to_handle(obj=uobject)
        prop = spear.to_handle(obj=prop)
        return self.entry_point_caller.call_on_game_thread("pre_edit_change", None, uobject, prop)

    def pre_edit_change_from_string(self, uobject, property_name):
        uobject = spear.to_handle(obj=uobject)
        return self.entry_point_caller.call_on_game_thread("pre_edit_change_from_string", None, uobject, property_name)

    def pre_edit_change_from_property_desc(self, property_desc):
        return self.entry_point_caller.call_on_game_thread("pre_edit_change_from_property_desc", None, property_desc)

    def post_edit_change(self, uobject, prop=0):
        uobject = spear.to_handle(obj=uobject)
        prop = spear.to_handle(obj=prop)
        return self.entry_point_caller.call_on_game_thread("post_edit_change", None, uobject, prop)

    def post_edit_change_from_string(self, uobject, property_name):
        uobject = spear.to_handle(obj=uobject)
        return self.entry_point_caller.call_on_game_thread("post_edit_change_from_string", None, uobject, property_name)

    def post_edit_change_from_property_desc(self, property_desc):
        return self.entry_point_caller.call_on_game_thread("post_edit_change_from_property_desc", None, property_desc)

    #
    # Spawn actor
    #

    def spawn_actor(self, uclass, location=None, rotation=None, spawn_parameters=None, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        location = location if location is not None else {"X": 0.0, "Y": 0.0, "Z": 0.0}
        rotation = rotation if rotation is not None else {"Pitch": 0.0, "Yaw": 0.0, "Roll": 0.0}
        spawn_parameters = spawn_parameters if spawn_parameters is not None else {}

        uclass = self.to_uclass(uclass=uclass)
        location = spear.to_json_string(obj=location)
        rotation = spear.to_json_string(obj=rotation)
        spawn_parameters = spawn_parameters.copy() # shallow copy to prevent this function from mutating user input

        if "TransformScaleMethod" not in spawn_parameters:
            spawn_parameters["TransformScaleMethod"] = "MultiplyWithRoot" # see Engine/Source/Runtime/Engine/Classes/Engine/World.h

        if "ObjectFlags" in spawn_parameters:
            object_flags = spawn_parameters.pop("ObjectFlags")
        else:
            object_flags = ["RF_Transactional"] # see Engine/Source/Runtime/Engine/Private/World.cpp

        spawn_parameters = spear.to_json_string(obj=spawn_parameters)

        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("spawn_actor", convert_func, self.get_world(), uclass, location, rotation, spawn_parameters, object_flags)

    #
    # Destroy actor
    #

    def destroy_actor(self, actor, net_force=False, should_modify_level=True):
        actor = spear.to_handle(obj=actor)
        return self.entry_point_caller.call_on_game_thread("destroy_actor", None, actor, net_force, should_modify_level)

    #
    # Create new object
    #

    def new_object(self, uclass, outer=0, name="", object_flags=None, template=0, copy_transients_from_class_defaults=False, external_package=0, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        object_flags = object_flags if object_flags is not None else ["RF_NoFlags"]
        uclass = self.to_uclass(uclass=uclass)
        outer = spear.to_handle(obj=outer)
        template = spear.to_handle(obj=template)
        external_package = spear.to_handle(obj=external_package)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("new_object", convert_func, outer, uclass, name, object_flags, template, copy_transients_from_class_defaults, external_package)

    #
    # Load object and class
    #

    def load_object(self, uclass, outer=0, name="", filename="", load_flags=None, sandbox=0, instancing_context=0, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        load_flags = load_flags if load_flags is not None else ["LOAD_None"]
        uclass = self.to_uclass(uclass=uclass)
        outer = spear.to_handle(obj=outer)

        # it is not supported to construct an UnrealObject using a UClass instance as the backing UObject
        if uclass == self.to_uclass(uclass="UClass"):
            assert as_handle

        return self.static_load_object(
            uclass=uclass,
            in_outer=outer,
            name=name,
            filename=filename,
            load_flags=load_flags,
            sandbox=sandbox,
            allow_object_reconciliation=True,
            instancing_context=instancing_context,
            as_handle=as_handle,
            as_unreal_object=as_unreal_object,
            with_sp_funcs=with_sp_funcs) # no need to convert result because we're delegating to another service function

    def load_class(self, uclass, outer=0, name="", filename="", load_flags=None, sandbox=0, as_handle=None, as_unreal_class=None):
        load_flags = load_flags if load_flags is not None else ["LOAD_None"]
        uclass = self.to_uclass(uclass=uclass)
        outer = spear.to_handle(obj=outer)
        return self.static_load_class(
            uclass=uclass,
            in_outer=outer,
            name=name,
            filename=filename,
            load_flags=load_flags,
            sandbox=sandbox,
            as_handle=as_handle,
            as_unreal_class=as_unreal_class) # no need to convert result because we're delegating to another service function

    def static_load_object(self, uclass, in_outer, name="", filename="", load_flags=None, sandbox=0, allow_object_reconciliation=True, instancing_context=0, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        load_flags = load_flags if load_flags is not None else ["LOAD_None"]
        uclass = self.to_uclass(uclass=uclass)
        in_outer = spear.to_handle(obj=in_outer)
        sandbox = spear.to_handle(obj=sandbox)
        instancing_context = spear.to_handle(obj=instancing_context)

        # it is not supported to construct an UnrealObject using a UClass instance as the backing UObject, even though UClass instances are technically UObjects
        if uclass == self.to_uclass(uclass="UClass"):
            assert as_handle

        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("static_load_object", convert_func, uclass, in_outer, name, filename, load_flags, sandbox, allow_object_reconciliation, instancing_context)

    def static_load_class(self, uclass, in_outer, name="", filename="", load_flags=None, sandbox=0, as_handle=None, as_unreal_class=None):
        load_flags = load_flags if load_flags is not None else ["LOAD_None"]
        uclass = self.to_uclass(uclass=uclass)
        in_outer = spear.to_handle(obj=in_outer)
        sandbox = spear.to_handle(obj=sandbox)
        convert_func = lambda result: self.to_unreal_class(obj=result, as_handle=as_handle, as_unreal_class=as_unreal_class)
        return self.entry_point_caller.call_on_game_thread("static_load_class", convert_func, uclass, in_outer, name, filename, load_flags, sandbox)

    #
    # Enable and disable garbage collection for uobject
    #

    def add_object_to_root(self, uobject):
        uobject = spear.to_handle(obj=uobject)
        return self.entry_point_caller.call_on_game_thread("add_object_to_root", None, uobject)

    def remove_object_from_root(self, uobject):
        uobject = spear.to_handle(obj=uobject)
        return self.entry_point_caller.call_on_game_thread("remove_object_from_root", None, uobject)

    #
    # Find, get, and set console variable
    #

    def find_console_variable_by_name(self, console_variable_name):
        return self.entry_point_caller.call_on_game_thread("find_console_variable_by_name", None, console_variable_name)

    # Returns "bool", "int", "float", or "string", see Unreal::getConsoleVariableTypeAsString(...) in
    # cpp/unreal_plugins/SpCore/Source/SpCore/Unreal.h.

    def get_console_variable_type_by_handle(self, cvar):
        cvar = spear.to_handle(obj=cvar)
        return self.entry_point_caller.call_on_game_thread("get_console_variable_type_by_handle", None, cvar)

    def get_console_variable_type_by_name(self, console_variable_name):
        return self.entry_point_caller.call_on_game_thread("get_console_variable_type_by_name", None, console_variable_name)

    # Returns a list containing a single flag (e.g., ["ECVF_SetByCode"]) that can be passed directly to
    # set_console_variable_value_by_*(...) as set_by_flags. Unreal defines ECVF_SetByConstructor and ECVF_Default with
    # the same value, so ECVF_SetByConstructor is returned as ECVF_Default.

    def get_console_variable_set_by_flags_by_handle(self, cvar):
        cvar = spear.to_handle(obj=cvar)
        return self.entry_point_caller.call_on_game_thread("get_console_variable_set_by_flags_by_handle", None, cvar)

    def get_console_variable_set_by_flags_by_name(self, console_variable_name):
        return self.entry_point_caller.call_on_game_thread("get_console_variable_set_by_flags_by_name", None, console_variable_name)

    def get_console_variable_value_by_handle_as_bool(self, cvar):
        cvar = spear.to_handle(obj=cvar)
        return self.entry_point_caller.call_on_game_thread("get_console_variable_value_by_handle_as_bool", None, cvar)

    def get_console_variable_value_by_handle_as_int(self, cvar):
        cvar = spear.to_handle(obj=cvar)
        return self.entry_point_caller.call_on_game_thread("get_console_variable_value_by_handle_as_int", None, cvar)

    def get_console_variable_value_by_handle_as_float(self, cvar):
        cvar = spear.to_handle(obj=cvar)
        return self.entry_point_caller.call_on_game_thread("get_console_variable_value_by_handle_as_float", None, cvar)

    def get_console_variable_value_by_handle_as_string(self, cvar):
        cvar = spear.to_handle(obj=cvar)
        return self.entry_point_caller.call_on_game_thread("get_console_variable_value_by_handle_as_string", None, cvar)

    def get_console_variable_value_by_name_as_bool(self, console_variable_name):
        return self.entry_point_caller.call_on_game_thread("get_console_variable_value_by_name_as_bool", None, console_variable_name)

    def get_console_variable_value_by_name_as_int(self, console_variable_name):
        return self.entry_point_caller.call_on_game_thread("get_console_variable_value_by_name_as_int", None, console_variable_name)

    def get_console_variable_value_by_name_as_float(self, console_variable_name):
        return self.entry_point_caller.call_on_game_thread("get_console_variable_value_by_name_as_float", None, console_variable_name)

    def get_console_variable_value_by_name_as_string(self, console_variable_name):
        return self.entry_point_caller.call_on_game_thread("get_console_variable_value_by_name_as_string", None, console_variable_name)

    def set_console_variable_value_by_handle(self, cvar, value, set_by_flags=None, tag="", set_with_current_priority=None):
        cvar = spear.to_handle(obj=cvar)
        value = spear.to_scalar(obj=value) # convert NumPy scalars to Python scalars, so we can dispatch on value's type below

        # If set_with_current_priority is True, set the value at the variable's current priority (i.e., without
        # changing its ECVF_SetBy* provenance), which is what IConsoleVariable::SetWithCurrentPriority(...) does and
        # is mutually exclusive with set_by_flags. Otherwise set the value at set_by_flags (default ECVF_SetByCode),
        # which is what IConsoleVariable::Set(...) does. In both cases, tag is optional (default NAME_None).

        if set_with_current_priority:
            assert set_by_flags is None
            if isinstance(value, bool):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_with_current_priority_by_handle_from_bool", None, cvar, value, tag)
            elif isinstance(value, numbers.Integral):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_with_current_priority_by_handle_from_int", None, cvar, value, tag)
            elif isinstance(value, float):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_with_current_priority_by_handle_from_float", None, cvar, value, tag)
            elif isinstance(value, str):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_with_current_priority_by_handle_from_string", None, cvar, value, tag)
            else:
                assert False
        else:
            set_by_flags = set_by_flags if set_by_flags is not None else ["ECVF_SetByCode"]
            if isinstance(value, bool):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_by_handle_from_bool", None, cvar, value, set_by_flags, tag)
            elif isinstance(value, numbers.Integral):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_by_handle_from_int", None, cvar, value, set_by_flags, tag)
            elif isinstance(value, float):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_by_handle_from_float", None, cvar, value, set_by_flags, tag)
            elif isinstance(value, str):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_by_handle_from_string", None, cvar, value, set_by_flags, tag)
            else:
                assert False

    def set_console_variable_value_by_name(self, console_variable_name, value, set_by_flags=None, tag="", set_with_current_priority=None):
        value = spear.to_scalar(obj=value) # convert NumPy scalars to Python scalars, so we can dispatch on value's type below

        # See set_console_variable_value_by_handle(...).

        if set_with_current_priority:
            assert set_by_flags is None
            if isinstance(value, bool):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_with_current_priority_by_name_from_bool", None, console_variable_name, value, tag)
            elif isinstance(value, numbers.Integral):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_with_current_priority_by_name_from_int", None, console_variable_name, value, tag)
            elif isinstance(value, float):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_with_current_priority_by_name_from_float", None, console_variable_name, value, tag)
            elif isinstance(value, str):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_with_current_priority_by_name_from_string", None, console_variable_name, value, tag)
            else:
                assert False
        else:
            set_by_flags = set_by_flags if set_by_flags is not None else ["ECVF_SetByCode"]
            if isinstance(value, bool):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_by_name_from_bool", None, console_variable_name, value, set_by_flags, tag)
            elif isinstance(value, numbers.Integral):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_by_name_from_int", None, console_variable_name, value, set_by_flags, tag)
            elif isinstance(value, float):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_by_name_from_float", None, console_variable_name, value, set_by_flags, tag)
            elif isinstance(value, str):
                return self.entry_point_caller.call_on_game_thread("set_console_variable_value_by_name_from_string", None, console_variable_name, value, set_by_flags, tag)
            else:
                assert False

    #
    # Execute console command
    #

    def execute_console_command(self, command):
        return self.entry_point_caller.call_on_game_thread("execute_console_command", None, self.get_world(), command)

    #
    # Flush output log messages
    #

    def flush_output_log_messages(self):
        return self.entry_point_caller.call_on_worker_thread("flush_output_log_messages", None)

    #
    # Get message log names and messages
    #

    def get_message_log_names(self):
        return self.entry_point_caller.call_on_game_thread("get_message_log_names", None)

    def get_message_log_messages(self, name):
        return self.entry_point_caller.call_on_game_thread("get_message_log_messages", None, name)

    #
    # Stable name helper functions
    #

    def get_stable_name_for_actor(self, actor, include_unreal_id=False):
        actor = spear.to_handle(obj=actor)
        return self.entry_point_caller.call_on_game_thread("get_stable_name_for_actor", None, actor, include_unreal_id)

    def can_set_stable_name_for_actor(self, actor):
        actor = spear.to_handle(obj=actor)
        return self.entry_point_caller.call_on_game_thread("can_set_stable_name_for_actor", None, actor)

    def set_stable_name_for_actor(self, actor, stable_name):
        actor = spear.to_handle(obj=actor)
        self.entry_point_caller.call_on_game_thread("set_stable_name_for_actor", None, actor, stable_name)

    def try_set_stable_name_for_actor(self, actor, stable_name):
        actor = spear.to_handle(obj=actor)
        return self.entry_point_caller.call_on_game_thread("try_set_stable_name_for_actor", None, actor, stable_name)

    def get_stable_name_for_component(self, component, include_actor_stable_name=False, include_actor_unreal_id=False):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        component = spear.to_handle(obj=component)
        return self.entry_point_caller.call_on_game_thread("get_stable_name_for_component", None, component, include_actor_stable_name, include_actor_unreal_id)

    #
    # Get actor and component tags
    #

    def get_actor_tags(self, actor):
        actor = spear.to_handle(obj=actor)
        return self.entry_point_caller.call_on_game_thread("get_actor_tags", None, actor)

    def get_component_tags(self, component):
        component = spear.to_handle(obj=component)
        return self.entry_point_caller.call_on_game_thread("get_component_tags", None, component)

    #
    # Find actors unconditionally and return a list or dict
    #

    def find_actors(self, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors", convert_func, self.get_world())

    def find_actors_as_dict(self, include_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_as_map", convert_func, self.get_world(), include_unreal_id)

    #
    # Get components unconditionally and return a list or dict
    #

    def get_components(self, actor, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_components", convert_func, actor)

    def get_components_as_dict(self, actor, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        actor = spear.to_handle(obj=actor)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_components_as_map", convert_func, actor, include_actor_stable_name, include_actor_unreal_id)

    #
    # Get children components unconditionally and return a list or dict
    #

    def get_children_components_for_actor(self, parent, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor", convert_func, parent, include_all_descendants)

    def get_children_components_for_actor_as_dict(self, parent, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_as_map", convert_func, parent, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    def get_children_components_for_scene_component(self, parent, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component", convert_func, parent, include_all_descendants)

    def get_children_components_for_scene_component_as_dict(self, parent, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_as_map", convert_func, parent, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    #
    # Find actors conditionally and return a list
    #

    def find_actors_by_name(self, actor_name, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_name", convert_func, uclass, self.get_world(), actor_name)

    def find_actors_by_tag(self, tag, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_tag", convert_func, uclass, self.get_world(), tag)

    def find_actors_by_tags_any(self, tags, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_tags_any", convert_func, uclass, self.get_world(), tags)

    def find_actors_by_tags_all(self, tags, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_tags_all", convert_func, uclass, self.get_world(), tags)

    def find_actors_by_class(self, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_class", convert_func, uclass, self.get_world())

    #
    # Find actors conditionally and return a dict
    #

    def find_actors_by_name_as_dict(self, actor_name, uclass, include_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_name_as_map", convert_func, uclass, self.get_world(), actor_name, include_unreal_id)

    def find_actors_by_tag_as_dict(self, tag, uclass, include_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_tag_as_map", convert_func, uclass, self.get_world(), tag, include_unreal_id)

    def find_actors_by_tags_any_as_dict(self, tags, uclass, include_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_tags_any_as_map", convert_func, uclass, self.get_world(), tags, include_unreal_id)

    def find_actors_by_tags_all_as_dict(self, tags, uclass, include_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_tags_all_as_map", convert_func, uclass, self.get_world(), tags, include_unreal_id)

    def find_actors_by_class_as_dict(self, uclass, include_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actors_by_class_as_map", convert_func, uclass, self.get_world(), include_unreal_id)

    #
    # Find actor conditionally
    #

    def find_actor_by_name(self, actor_name, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actor_by_name", convert_func, uclass, self.get_world(), actor_name)

    def find_actor_by_tag(self, tag, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actor_by_tag", convert_func, uclass, self.get_world(), tag)

    def find_actor_by_tags_any(self, tags, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actor_by_tags_any", convert_func, uclass, self.get_world(), tags)

    def find_actor_by_tags_all(self, tags, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actor_by_tags_all", convert_func, uclass, self.get_world(), tags)

    def find_actor_by_class(self, uclass, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("find_actor_by_class", convert_func, uclass, self.get_world())

    #
    # Get components conditionally and return a list
    #

    def get_components_by_name(self, actor, component_name, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_components_by_name", convert_func, uclass, actor, component_name, include_from_child_actors)

    def get_components_by_path(self, actor, component_path, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_components_by_path", convert_func, uclass, actor, component_path, include_from_child_actors)

    def get_components_by_tag(self, actor, tag, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_components_by_tag", convert_func, uclass, actor, tag, include_from_child_actors)

    def get_components_by_tags_any(self, actor, tags, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_components_by_tags_any", convert_func, uclass, actor, tags, include_from_child_actors)

    def get_components_by_tags_all(self, actor, tags, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_components_by_tags_all", convert_func, uclass, actor, tags, include_from_child_actors)

    def get_components_by_class(self, actor, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_components_by_class", convert_func, uclass, actor, include_from_child_actors)

    #
    # Get components conditionally and return a dict
    #

    def get_components_by_name_as_dict(self, actor, component_name, uclass, include_from_child_actors=False, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_from_child_actors:
            assert include_actor_stable_name # components from different actors can have the same name
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_components_by_name_as_map", convert_func, uclass, actor, component_name, include_from_child_actors, include_actor_stable_name, include_actor_unreal_id)

    def get_components_by_path_as_dict(self, actor, component_path, uclass, include_from_child_actors=False, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_from_child_actors:
            assert include_actor_stable_name # components from different actors can have the same name
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_components_by_path_as_map", convert_func, uclass, actor, component_path, include_from_child_actors, include_actor_stable_name, include_actor_unreal_id)

    def get_components_by_tag_as_dict(self, actor, tag, uclass, include_from_child_actors=False, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_from_child_actors:
            assert include_actor_stable_name # components from different actors can have the same name
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_components_by_tag_as_map", convert_func, uclass, actor, tag, include_from_child_actors, include_actor_stable_name, include_actor_unreal_id)

    def get_components_by_tags_any_as_dict(self, actor, tags, uclass, include_from_child_actors=False, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_from_child_actors:
            assert include_actor_stable_name # components from different actors can have the same name
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_components_by_tags_any_as_map", convert_func, uclass, actor, tags, include_from_child_actors, include_actor_stable_name, include_actor_unreal_id)

    def get_components_by_tags_all_as_dict(self, actor, tags, uclass, include_from_child_actors=False, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_from_child_actors:
            assert include_actor_stable_name # components from different actors can have the same name
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_components_by_tags_all_as_map", convert_func, uclass, actor, tags, include_from_child_actors, include_actor_stable_name, include_actor_unreal_id)

    def get_components_by_class_as_dict(self, actor, uclass, include_from_child_actors=False, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_from_child_actors:
            assert include_actor_stable_name # components from different actors can have the same name
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_components_by_class_as_map", convert_func, uclass, actor, include_from_child_actors, include_actor_stable_name, include_actor_unreal_id)

    #
    # Get component conditionally
    #

    def get_component_by_name(self, actor, component_name, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_component_by_name", convert_func, uclass, actor, component_name, include_from_child_actors)

    def get_component_by_path(self, actor, component_path, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_component_by_path", convert_func, uclass, actor, component_path, include_from_child_actors)

    def get_component_by_tag(self, actor, tag, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_component_by_tag", convert_func, uclass, actor, tag, include_from_child_actors)

    def get_component_by_tags_any(self, actor, tags, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_component_by_tags_any", convert_func, uclass, actor, tags, include_from_child_actors)

    def get_component_by_tags_all(self, actor, tags, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_component_by_tags_all", convert_func, uclass, actor, tags, include_from_child_actors)

    def get_component_by_class(self, actor, uclass, include_from_child_actors=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        actor = spear.to_handle(obj=actor)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_component_by_class", convert_func, uclass, actor, include_from_child_actors)

    #
    # Get children components conditionally from an actor and return a list
    #

    def get_children_components_for_actor_by_name(self, parent, child_component_name, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_name", convert_func, uclass, parent, child_component_name, include_all_descendants)

    def get_children_components_for_actor_by_tag(self, parent, tag, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_tag", convert_func, uclass, parent, tag, include_all_descendants)

    def get_children_components_for_actor_by_tags_any(self, parent, tags, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_tags_any", convert_func, uclass, parent, tags, include_all_descendants)

    def get_children_components_for_actor_by_tags_all(self, parent, tags, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_tags_all", convert_func, uclass, parent, tags, include_all_descendants)

    def get_children_components_for_actor_by_class(self, parent, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_class", convert_func, uclass, parent, include_all_descendants)

    #
    # Get children components conditionally from an actor and return a dict
    #

    def get_children_components_for_actor_by_name_as_dict(self, parent, child_component_name, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_name_as_map", convert_func, uclass, parent, child_component_name, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    def get_children_components_for_actor_by_tag_as_dict(self, parent, tag, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_tag_as_map", convert_func, uclass, parent, tag, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    def get_children_components_for_actor_by_tags_any_as_dict(self, parent, tags, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_tags_any_as_map", convert_func, uclass, parent, tags, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    def get_children_components_for_actor_by_tags_all_as_dict(self, parent, tags, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_tags_all_as_map", convert_func, uclass, parent, tags, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    def get_children_components_for_actor_by_class_as_dict(self, parent, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_actor_by_class_as_map", convert_func, uclass, parent, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    #
    # Get child component conditionally from an actor
    #

    def get_child_component_for_actor_by_name(self, parent, child_component_name, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_actor_by_name", convert_func, uclass, parent, child_component_name, include_all_descendants)

    def get_child_component_for_actor_by_tag(self, parent, tag, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_actor_by_tag", convert_func, uclass, parent, tag, include_all_descendants)

    def get_child_component_for_actor_by_tags_any(self, parent, tags, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_actor_by_tags_any", convert_func, uclass, parent, tags, include_all_descendants)

    def get_child_component_for_actor_by_tags_all(self, parent, tags, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_actor_by_tags_all", convert_func, uclass, parent, tags, include_all_descendants)

    def get_child_component_for_actor_by_class(self, parent, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_actor_by_class", convert_func, uclass, parent, include_all_descendants)

    #
    # Get children components conditionally from a scene component and return a list
    #

    def get_children_components_for_scene_component_by_name(self, parent, child_component_name, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_name", convert_func, uclass, parent, child_component_name, include_all_descendants)

    def get_children_components_for_scene_component_by_tag(self, parent, tag, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_tag", convert_func, uclass, parent, tag, include_all_descendants)

    def get_children_components_for_scene_component_by_tags_any(self, parent, tags, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_tags_any", convert_func, uclass, parent, tags, include_all_descendants)

    def get_children_components_for_scene_component_by_tags_all(self, parent, tags, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_tags_all", convert_func, uclass, parent, tags, include_all_descendants)

    def get_children_components_for_scene_component_by_class(self, parent, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_class", convert_func, uclass, parent, include_all_descendants)

    #
    # Get children components conditionally from a scene component and return a dict
    #

    def get_children_components_for_scene_component_by_name_as_dict(self, parent, child_component_name, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_name_as_map", convert_func, uclass, parent, child_component_name, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    def get_children_components_for_scene_component_by_tag_as_dict(self, parent, tag, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_tag_as_map", convert_func, uclass, parent, tag, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    def get_children_components_for_scene_component_by_tags_any_as_dict(self, parent, tags, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_tags_any_as_map", convert_func, uclass, parent, tags, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    def get_children_components_for_scene_component_by_tags_all_as_dict(self, parent, tags, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_tags_all_as_map", convert_func, uclass, parent, tags, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    def get_children_components_for_scene_component_by_class_as_dict(self, parent, uclass, include_all_descendants=True, include_actor_stable_name=False, include_actor_unreal_id=False, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        if include_actor_unreal_id:
            assert include_actor_stable_name # include_actor_unreal_id requires include_actor_stable_name
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self._to_component_dict(dict_=self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs), include_actor_stable_name=include_actor_stable_name)
        return self.entry_point_caller.call_on_game_thread("get_children_components_for_scene_component_by_class_as_map", convert_func, uclass, parent, include_all_descendants, include_actor_stable_name, include_actor_unreal_id)

    #
    # Get child component conditionally from a scene component
    #

    def get_child_component_for_scene_component_by_name(self, parent, child_component_name, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_scene_component_by_name", convert_func, uclass, parent, child_component_name, include_all_descendants)

    def get_child_component_for_scene_component_by_tag(self, parent, tag, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_scene_component_by_tag", convert_func, uclass, parent, tag, include_all_descendants)

    def get_child_component_for_scene_component_by_tags_any(self, parent, tags, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_scene_component_by_tags_any", convert_func, uclass, parent, tags, include_all_descendants)

    def get_child_component_for_scene_component_by_tags_all(self, parent, tags, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_scene_component_by_tags_all", convert_func, uclass, parent, tags, include_all_descendants)

    def get_child_component_for_scene_component_by_class(self, parent, uclass, include_all_descendants=True, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("get_child_component_for_scene_component_by_class", convert_func, uclass, parent, include_all_descendants)

    #
    # Create component
    #

    def create_component(self, owner, component_name, uclass, object_flags=None, template=0, copy_transients_from_class_defaults=False, external_package=0, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        owner = spear.to_handle(obj=owner)
        uclass = self.to_uclass(uclass=uclass)
        object_flags = object_flags if object_flags is not None else ["RF_NoFlags"]
        template = spear.to_handle(obj=template)
        external_package = spear.to_handle(obj=external_package)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("create_component_outside_owner_constructor_by_class", convert_func, uclass, owner, component_name, object_flags, template, copy_transients_from_class_defaults, external_package)

    def create_scene_component_for_actor(self, owner, scene_component_name, uclass, object_flags=None, template=0, copy_transients_from_class_defaults=False, external_package=0, as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        owner = spear.to_handle(obj=owner)
        uclass = self.to_uclass(uclass=uclass)
        object_flags = object_flags if object_flags is not None else ["RF_NoFlags"]
        template = spear.to_handle(obj=template)
        external_package = spear.to_handle(obj=external_package)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("create_scene_component_outside_owner_constructor_for_actor_by_class", convert_func, uclass, owner, scene_component_name, object_flags, template, copy_transients_from_class_defaults, external_package)

    def create_scene_component_for_object(self, owner, parent, scene_component_name, uclass, object_flags=None, template=0, copy_transients_from_class_defaults=False, external_package=0, socket_name="", as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        owner = spear.to_handle(obj=owner)
        parent = spear.to_handle(obj=parent)
        uclass = self.to_uclass(uclass=uclass)
        object_flags = object_flags if object_flags is not None else ["RF_NoFlags"]
        template = spear.to_handle(obj=template)
        external_package = spear.to_handle(obj=external_package)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("create_scene_component_outside_owner_constructor_for_object_by_class", convert_func, uclass, owner, parent, scene_component_name, object_flags, template, copy_transients_from_class_defaults, external_package, socket_name)

    def create_scene_component_for_scene_component(self, owner, scene_component_name, uclass, object_flags=None, template=0, copy_transients_from_class_defaults=False, external_package=0, socket_name="", as_handle=None, as_unreal_object=None, with_sp_funcs=None):
        owner = spear.to_handle(obj=owner)
        uclass = self.to_uclass(uclass=uclass)
        object_flags = object_flags if object_flags is not None else ["RF_NoFlags"]
        template = spear.to_handle(obj=template)
        external_package = spear.to_handle(obj=external_package)
        convert_func = lambda result: self.to_unreal_object(obj=result, as_handle=as_handle, as_unreal_object=as_unreal_object, with_sp_funcs=with_sp_funcs)
        return self.entry_point_caller.call_on_game_thread("create_scene_component_outside_owner_constructor_for_scene_component_by_class", convert_func, uclass, owner, scene_component_name, object_flags, template, copy_transients_from_class_defaults, external_package, socket_name)

    #
    # Destroy component
    #

    def destroy_component(self, component, promote_children=False):
        component = spear.to_handle(obj=component)
        return self.entry_point_caller.call_on_game_thread("destroy_component_outside_owner_constructor", None, component, promote_children)

    #
    # Helper functions for getting ustruct and uclass handles
    #

    def to_ustruct(self, ustruct):
        if isinstance(ustruct, bool):
            assert False
        elif isinstance(ustruct, numbers.Integral):
            return spear.to_handle(obj=ustruct)
        elif isinstance(ustruct, str):
            if ustruct.startswith("0x"):
                return spear.to_handle_from_string(string=ustruct)
            elif ustruct in self.get_static_struct_descs_by_name():
                return self.get_static_struct_descs_by_name()[ustruct].static_struct
            else:
                assert False
        elif isinstance(ustruct, spear.SpHandle):
            return ustruct
        elif isinstance(ustruct, spear.UnrealStruct):
            return ustruct.ustruct
        elif isinstance(ustruct, spear.UnrealClass):
            return ustruct.uclass
        else:
            assert False

    def to_uclass(self, uclass):
        if isinstance(uclass, bool):
            assert False
        elif isinstance(uclass, numbers.Integral):
            return spear.to_handle(obj=uclass)
        elif isinstance(uclass, str):
            if uclass.startswith("0x"):
                return spear.to_handle_from_string(string=uclass)
            elif uclass in self.get_static_class_descs_by_name():
                return self.get_static_class_descs_by_name()[uclass].static_class
            else:
                assert False
        elif isinstance(uclass, spear.SpHandle):
            return uclass
        elif isinstance(uclass, spear.UnrealClass):
            return uclass.uclass
        else:
            assert False

    def get_static_struct_descs(self):
        return self.get_top_level_service()._static_struct_descs

    def get_static_class_descs(self):
        return self.get_top_level_service()._static_class_descs

    def get_static_struct_descs_by_name(self):
        return self.get_top_level_service()._static_struct_descs_by_name

    def get_static_class_descs_by_name(self):
        return self.get_top_level_service()._static_class_descs_by_name

    def get_static_struct_descs_by_id(self):
        return self.get_top_level_service()._static_struct_descs_by_id

    def get_static_class_descs_by_id(self):
        return self.get_top_level_service()._static_class_descs_by_id

    def get_static_class_derived_infos_by_id(self):
        return self.get_top_level_service()._static_class_derived_infos_by_id

    #
    # Helper function for converting component dicts
    #

    # Component names are FNames, so a component dict is case-insensitive, but if the keys include actor stable names,
    # then we compare the actor part case-sensitively, because actor stable names are case-sensitive.
    def _to_component_dict(self, dict_, include_actor_stable_name):
        if include_actor_stable_name:
            return spear.to_case_insensitive(obj=dict_, recursive=False, get_key_func=self._get_component_key)
        else:
            return spear.to_case_insensitive(obj=dict_, recursive=False)

    # Keys have the form "actor:component", so we split on the last ":", and compare the actor part case-sensitively and
    # the component part case-insensitively, consistent with UnrealUtils::toMap(...). If an actor's stable name is empty
    # (which can happen because it is allowed to set an actor's stable name to ""), then its components' keys don't
    # contain ":", so we compare the entire key case-insensitively because there is nothing to compare case-sensitively.
    # This is a static method rather than a function nested inside _to_component_dict(...), so every component dict
    # uses the same get_key_func object, and therefore component dicts with the same contents compare equal.
    @staticmethod
    def _get_component_key(key):
        actor_part, sep, component_part = key.rpartition(":")
        return actor_part + sep + component_part.lower()
