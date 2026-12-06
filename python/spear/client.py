#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import spear
import time

if spear.__can_import_spear_ext__:
    import spear_ext


#
# Client
#

class Client():
    def __init__(self, config):
        self._config = config
        self.client = None

    # validate_func is an optional function that takes no arguments and returns a bool. If LAUNCH_MODE is
    # "editor" or "game", we call validate_func before each attempt to connect, and we stop trying to connect
    # if it returns False.
    def initialize(self, validate_func=None):

        spear.log_current_function()
        spear.log("Initializing client...")

        connected = False
        initialized = False

        # If we're connecting to an already running Unreal executable, then we assume that the server is
        # already running and only try to connect once.
        if self._config.SPEAR.LAUNCH_MODE == "none":

            try:
                # Once a connection has been established, the client will wait for timeout seconds before
                # throwing when calling a server function.
                spear.log("Attempting to connect to server...")
                if spear.__can_import_spear_ext__:
                    self.client = spear_ext.Client(self._config.SPEAR.CLIENT.RPC_SERVER_ADDRESS, self._config.SP_SERVICES.RPC_SERVICE.RPC_SERVER_PORT, self._config.SPEAR.CLIENT.SUPPRESS_DEFAULT_LOGGING)
                    self.client.set_timeout(int(self._config.SPEAR.CLIENT.INTERNAL_TIMEOUT_SECONDS)*1000)
                elif spear.__can_import_unreal__:
                    self.client = spear.editor.Client(
                        address=self._config.SPEAR.CLIENT.RPC_SERVER_ADDRESS,
                        port=self._config.SP_SERVICES.RPC_SERVICE.RPC_SERVER_PORT,
                        timeout=float(self._config.SPEAR.CLIENT.INTERNAL_TIMEOUT_SECONDS),
                        reconnect_limit=int(self._config.SPEAR.CLIENT.EDITOR_INTERNAL_RECONNECT_LIMIT))
                else:
                    assert False
                connected = self.client.ping() == "ping"
            except Exception as e:
                spear.log("Exception: ", e)

        # Otherwise try to connect repeatedly, since the server might not have started yet.
        elif self._config.SPEAR.LAUNCH_MODE in ["editor", "game"]:

            # We assume we're in standalone Python, because if we were in editor Python, we would have
            # already set LAUNCH_MODE == "none".
            assert spear.__can_import_spear_ext__
            assert not spear.__can_import_unreal__

            start_time_seconds = time.time()
            elapsed_time_seconds = time.time() - start_time_seconds
            while elapsed_time_seconds < self._config.SPEAR.CLIENT.INITIALIZE_MAX_TIME_SECONDS:

                # Give the caller a chance to stop trying to connect early, e.g., if the Unreal executable
                # has crashed.
                if validate_func is not None and not validate_func():
                    spear.log("ERROR: validate_func returned False, giving up...")
                    break

                try:
                    # Once a connection has been established, the client will wait for timeout seconds before
                    # throwing when calling a server function.
                    spear.log("Attempting to connect to server...")
                    self.client = spear_ext.Client(self._config.SPEAR.CLIENT.RPC_SERVER_ADDRESS, self._config.SP_SERVICES.RPC_SERVICE.RPC_SERVER_PORT, self._config.SPEAR.CLIENT.SUPPRESS_DEFAULT_LOGGING)
                    self.client.set_timeout(int(self._config.SPEAR.CLIENT.INTERNAL_TIMEOUT_SECONDS)*1000)
                    connected = self.client.ping() == "ping"
                    break

                except RuntimeError:
                    # There is no need to log the exception because this case is expected until we can
                    # successfully connect to the server, which is why we set verbose=False when terminating
                    # the client.
                    self.terminate(verbose=False)

                except Exception as e:
                    spear.log("Exception: ", e)
                    break

                time.sleep(self._config.SPEAR.CLIENT.INITIALIZE_SLEEP_TIME_SECONDS)
                elapsed_time_seconds = time.time() - start_time_seconds

        else:
            assert False

        if connected:
            spear.log("Connected to server.")

            # spear.editor.Client doesn't have a watchdog
            if spear.__can_import_spear_ext__:
                self.client.set_watchdog_sleep_time_seconds(self._config.SPEAR.CLIENT.WATCHDOG_SLEEP_TIME_SECONDS)
                self.client.set_watchdog_max_time_seconds(self._config.SPEAR.CLIENT.WATCHDOG_MAX_TIME_SECONDS)

            # Initializing the client can fail even if we're connected, e.g., if the spear_ext Python extension
            # module is out of sync with the server.
            try:
                self.client.initialize()
                initialized = True
            except Exception as e:
                spear.log("Exception: ", e)
                spear.log("ERROR: Couldn't initialize client, giving up...")
        else:
            spear.log("ERROR: Couldn't connect to RPC server, giving up...")

        if initialized:
            self.client.force_return_aligned_arrays = self._config.SPEAR.CLIENT.FORCE_RETURN_ALIGNED_ARRAYS
            self.client.verbose_rpc_calls = self._config.SPEAR.CLIENT.VERBOSE_RPC_CALLS
            self.client.verbose_allocations = self._config.SPEAR.CLIENT.VERBOSE_ALLOCATIONS
            self.client.verbose_exceptions = self._config.SPEAR.CLIENT.VERBOSE_EXCEPTIONS
            spear.log("Finished initializing client.")
        else:
            self.terminate()

        return initialized

    def terminate(self, verbose=True):
        if verbose:
            spear.log_current_function()
            spear.log(f"Terminating client...")
        if self.client is not None:
            self.client.terminate()
            self.client = None
        if verbose:
            spear.log("Finished terminating client.")

    def __repr__(self):
        return f"Client(client={self.client})"
