#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import spear


class ConsoleService(spear.Service):
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, config):
        assert sp_func_service.is_top_level_service()
        assert unreal_service.is_top_level_service()

        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            config=config)

    #
    # Get console variable value
    #

    def exists(self, name):
        return self.unreal_service.find_console_variable_by_name(console_variable_name=name).ptr != 0

    def get_cvar(self, name):
        return self._get_cvar_as(name=name, as_type=self._get_cvar_type(name=name))

    #
    # Set console variable value
    #

    def set_cvar(self, name, value, set_by_flags=None, tag="", set_with_current_priority=None):
        return self.unreal_service.set_console_variable_value_by_name(console_variable_name=name, value=value, set_by_flags=set_by_flags, tag=tag, set_with_current_priority=set_with_current_priority)

    #
    # Execute console command
    #

    def execute_command(self, command):
        return self.unreal_service.execute_console_command(command=command)

    #
    # Flush output log messages
    #

    def flush_output_log_messages(self):
        return self.unreal_service.flush_output_log_messages()

    #
    # Get message log names and messages
    #

    def get_message_log_names(self):
        return self.unreal_service.get_message_log_names()

    def get_message_log_messages(self, name):
        return self.unreal_service.get_message_log_messages(name=name)

    #
    # Helper functions
    #

    # Returns bool, int, float, or str.
    def _get_cvar_type(self, name):
        type_name = self.unreal_service.get_console_variable_type_by_name(console_variable_name=name)
        types = {"bool": bool, "int": int, "float": float, "string": str}
        assert type_name in types
        return types[type_name]

    def _get_cvar_as(self, name, as_type):
        if as_type is bool:
            return self.unreal_service.get_console_variable_value_by_name_as_bool(console_variable_name=name)
        elif as_type is int:
            return self.unreal_service.get_console_variable_value_by_name_as_int(console_variable_name=name)
        elif as_type is float:
            return self.unreal_service.get_console_variable_value_by_name_as_float(console_variable_name=name)
        elif as_type is str:
            return self.unreal_service.get_console_variable_value_by_name_as_string(console_variable_name=name)
        else:
            assert False
