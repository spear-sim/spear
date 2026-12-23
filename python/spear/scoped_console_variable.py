#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import numbers
import numpy as np
import spear


#
# The ScopedConsoleVariable class is a Python version of the C++ ScopedConsoleVariable class (see
# cpp/unreal_plugins/SpCore/Source/SpCore/ScopedConsoleVariable.h). It saves the value of a console variable when
# constructed, and restores the saved value when restore() is called. If a ScopedConsoleVariable object is destroyed
# without calling restore(), a warning is logged. Saving and restoring are ref-counted per console
# variable, i.e., if there are multiple ScopedConsoleVariable objects for the same console variable, the value is saved
# when the first object is constructed, and restored when restore() is called on the last object. Unreal ignores
# attempts to set a console variable with a lower priority than the priority it was last set with, so we restore the
# saved value with the console variable's current priority. If verbose is True when setting a value, then setting and
# restoring the value are logged.
#
# Python ScopedConsoleVariable objects are ref-counted separately from C++ ScopedConsoleVariable objects, because
# Python can't guarantee that restore() is called, and if Python objects held references to C++ objects, then
# forgetting to call restore() would leak memory on the server. So it is the user's responsibility to restore Python
# ScopedConsoleVariable objects in the reverse order of any other operations that might modify the same console
# variables (e.g., initializing a USpSceneCaptureComponent2D).
#
# Most users will not need to instantiate this class directly, and will call get_scoped_console_variable(...) on a
# service or on the objects returned by instance.get_game() and instance.get_editor() instead.
#

# Keyed by application instance key (i.e., by server), because multiple services (e.g., the game and editor
# UnrealServices) and multiple spear.Instance objects can refer to the same console variables on the same server, see
# EngineService.get_application_instance_key().
_scoped_console_variable_entries = {}

class ScopedConsoleVariable:
    def __init__(self, unreal_service, name, value=None, verbose=False, set_by_flags=None, tag="", set_with_current_priority=None):

        assert unreal_service is not None
        assert unreal_service.is_top_level_service()

        # Initialize self._cvar first, because __del__(...) accesses it, and __del__(...) is called even if __init__(...) fails.
        self._cvar = None

        self._unreal_service = unreal_service
        self._name = name
        self._verbose = False

        self._cvar = self._unreal_service.find_console_variable_by_name(console_variable_name=name)
        assert self._cvar.ptr != 0

        types = {"bool": bool, "int": int, "float": float, "string": str}
        type_name = self._unreal_service.get_console_variable_type_by_handle(cvar=self._cvar)
        assert type_name in types
        self._type = types[type_name]

        entries = self._get_entries()
        if self._cvar.ptr not in entries:
            entries[self._cvar.ptr] = {
                "ref_count": 0,
                "initial_value_as_bool": self._get_value_as(as_type=bool),
                "initial_value_as_int": self._get_value_as(as_type=int),
                "initial_value_as_float": self._get_value_as(as_type=float),
                "initial_value_as_str": self._get_value_as(as_type=str)}
        entries[self._cvar.ptr]["ref_count"] += 1

        if value is not None:
            if set_with_current_priority:
                assert set_by_flags is None
                self.set_value_with_current_priority(value=value, verbose=verbose, tag=tag)
            else:
                self.set_value(value=value, verbose=verbose, set_by_flags=set_by_flags, tag=tag)

    def get_name(self):
        return self._name

    # Returns the value as the console variable's type.
    def get_value(self):
        return self._get_value_as(as_type=self._type)

    # The value when the first ScopedConsoleVariable object for this console variable was constructed, i.e., the value
    # that will be restored when restore() is called on the last ScopedConsoleVariable object for this console variable.
    def get_initial_value(self):
        return self._get_initial_value_as(as_type=self._type)

    # Setting a console variable executes its on-changed callbacks even if the value doesn't change, and some callbacks
    # are expensive, see ScopedConsoleVariable::setValue(...) in cpp/unreal_plugins/SpCore/Source/SpCore/ScopedConsoleVariable.h.
    # So we skip setting the value if the console variable already has the same value and the same priority. We don't
    # skip if a tag is specified, because Unreal records tagged values in the console variable's history. If verbose is
    # True, then restoring the value is also logged.
    def set_value(self, value, verbose=False, set_by_flags=None, tag=""):
        assert self._cvar is not None

        if set_by_flags is None:
            set_by_flags = ["ECVF_SetByCode"]

        if verbose:
            self._verbose = True

        if self._has_value(value=value) and set_by_flags == self._get_current_set_by_flags() and tag == "":
            if verbose:
                spear.log(f'Not setting console variable {self._name} because it already has the value {self._get_value_as(as_type=str)} with the same priority (set_by_flags: {set_by_flags}, tag: "{tag}")')
            return

        old_value = None
        if verbose:
            old_value = self._get_value_as(as_type=str)
        self._unreal_service.set_console_variable_value_by_handle(cvar=self._cvar, value=value, set_by_flags=set_by_flags, tag=tag)
        if verbose:
            spear.log(f'Set console variable {self._name} from its current value {old_value} to {self._get_value_as(as_type=str)} (set_by_flags: {set_by_flags}, tag: "{tag}")')

    def set_value_with_current_priority(self, value, verbose=False, tag=""):
        self.set_value(value=value, verbose=verbose, set_by_flags=self._get_current_set_by_flags(), tag=tag)

    # restore() must be called exactly once. After restore() is called, this object doesn't refer to a console variable
    # any more, and must not be used.
    def restore(self):
        assert self._cvar is not None

        entries = self._get_entries()
        assert self._cvar.ptr in entries
        entry = entries[self._cvar.ptr]
        assert entry["ref_count"] > 0

        # We only restore the initial value if it is different from the current value, see set_value(...).
        entry["ref_count"] -= 1
        if entry["ref_count"] == 0:
            initial_value = self.get_initial_value()
            old_value = self._get_value_as(as_type=str)
            set_by_flags = self._get_current_set_by_flags()
            tag = ""
            restored = False
            if not self._has_value(value=initial_value):
                self._unreal_service.set_console_variable_value_by_handle(cvar=self._cvar, value=initial_value, set_by_flags=set_by_flags, tag=tag)
                restored = True

            if self._verbose:
                if restored:
                    spear.log(f'Restored console variable {self._name} from {old_value} to its initial value of {self._get_value_as(as_type=str)} (set_by_flags: {set_by_flags}, tag: "{tag}")')
                else:
                    spear.log(f"Not restoring console variable {self._name} because it already has its initial value {old_value}")

            del entries[self._cvar.ptr]

        self._cvar = None
        self._verbose = False

    def _get_value_as(self, as_type):
        assert self._cvar is not None
        if as_type is bool:
            return self._unreal_service.get_console_variable_value_by_handle_as_bool(cvar=self._cvar)
        elif as_type is int:
            return self._unreal_service.get_console_variable_value_by_handle_as_int(cvar=self._cvar)
        elif as_type is float:
            return self._unreal_service.get_console_variable_value_by_handle_as_float(cvar=self._cvar)
        elif as_type is str:
            return self._unreal_service.get_console_variable_value_by_handle_as_string(cvar=self._cvar)
        else:
            assert False

    def _get_initial_value_as(self, as_type):
        assert self._cvar is not None
        entry = self._get_entries()[self._cvar.ptr]
        if as_type is bool:
            return entry["initial_value_as_bool"]
        elif as_type is int:
            return entry["initial_value_as_int"]
        elif as_type is float:
            return entry["initial_value_as_float"]
        elif as_type is str:
            return entry["initial_value_as_str"]
        else:
            assert False

    def _get_entries(self):
        application_instance_key = self._unreal_service.entry_point_caller.engine_service.get_application_instance_key()
        if application_instance_key not in _scoped_console_variable_entries:
            _scoped_console_variable_entries[application_instance_key] = {}
        return _scoped_console_variable_entries[application_instance_key]

    # The console variable's current priority, see UnrealService.get_console_variable_set_by_flags_by_handle(...).
    def _get_current_set_by_flags(self):
        return self._unreal_service.get_console_variable_set_by_flags_by_handle(cvar=self._cvar)

    # Returns True if setting the console variable to value would leave it unchanged. Unreal converts every value to a
    # string before parsing it as the console variable's type (see IConsoleVariable::Set(...) in
    # Engine/Source/Runtime/Core/Public/HAL/IConsoleManager.h), and our entry points convert Python values to C++ bool,
    # int, float, or std::string values first. So we mimic these conversions where they're straightforward, and
    # conservatively return False otherwise (e.g., when setting an int console variable to a float value). The C++
    # ScopedConsoleVariable class implements the same logic, see ScopedConsoleVariable::hasValue(...) in
    # cpp/unreal_plugins/SpCore/Source/SpCore/ScopedConsoleVariable.cpp.
    def _has_value(self, value):
        value = spear.to_scalar(obj=value)
        if self._type is bool:
            if isinstance(value, bool) or (isinstance(value, numbers.Integral) and value in [0, 1]):
                return self._get_value_as(as_type=bool) == bool(value)
            else:
                return False
        elif self._type is int:
            if isinstance(value, numbers.Integral):
                return self._get_value_as(as_type=int) == int(value)
            else:
                return False
        elif self._type is float:
            if isinstance(value, numbers.Integral):
                return np.float32(self._get_value_as(as_type=float)) == np.float32(int(value))
            elif isinstance(value, float):
                # IConsoleVariable::Set(float) formats the value with %g, i.e., with 6 significant digits, and our
                # entry point converts the value to a C++ float before calling IConsoleVariable::Set(float). So we
                # compare against the rounded value. We also compare against the unrounded value, so restore() doesn't
                # replace an unrounded initial value with its rounded equivalent.
                current_value = np.float32(self._get_value_as(as_type=float))
                return current_value == np.float32(value) or current_value == np.float32("%g" % np.float32(value))
            else:
                return False
        elif self._type is str:
            if isinstance(value, str):
                return self._get_value_as(as_type=str) == value
            else:
                return False
        else:
            assert False

    def __del__(self):
        if self._cvar is not None:
            spear.log(f"WARNING: ScopedConsoleVariable for {self._name} was destroyed without calling restore(), so its initial value won't be restored...")

    def __repr__(self):
        return f'ScopedConsoleVariable(name="{self._name}", cvar={self._cvar}, type={self._type})'
