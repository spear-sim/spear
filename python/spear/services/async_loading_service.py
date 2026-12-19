#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import time
import spear


class AsyncLoadingService(spear.Service):
    def __init__(self, entry_point_caller, sp_func_service, unreal_service, engine_globals_service, cdo, config):
        assert sp_func_service.is_top_level_service()
        assert unreal_service.is_top_level_service()
        assert engine_globals_service.is_top_level_service()

        super().__init__(
            entry_point_caller=entry_point_caller,
            sp_func_service=sp_func_service,
            unreal_service=unreal_service,
            cdo=cdo,
            config=config)

        self._engine_globals_service = engine_globals_service
        self._asset_registry = None

        self._landscape_subsystem = None
        self._world_partition_subsystem = None

        # Some functions depend on objects that are obtained in initialize(), so these functions assert that
        # initialize() has been called.
        self._initialized = False

    def initialize(self):
        asset_registry_uclass = self.unreal_service.get_static_class(uclass="IAssetRegistry")
        asset_registry_handle = self.cdo.UAssetRegistryHelpers.GetAssetRegistry(as_handle=True)
        self._asset_registry = self.get_unreal_object(uobject=asset_registry_handle, uclass=asset_registry_uclass)

        self._landscape_subsystem = self.unreal_service.get_subsystem(subsystem_provider_class_name="UWorld", subsystem_uclass="ULandscapeSubsystem")
        self._world_partition_subsystem = self.unreal_service.get_subsystem(subsystem_provider_class_name="UWorld", subsystem_uclass="UWorldPartitionSubsystem")

        self._initialized = True

    #
    # Catch-all functions
    #

    def is_engine_idle(self, verbose=False, return_detailed_info=False):

        is_with_editor = self._engine_globals_service.is_with_editor()

        asset_compiling_manager_return_values = self.is_asset_compiling_manager_idle(return_detailed_info=True)
        asset_compiling_manager_idle = asset_compiling_manager_return_values["idle"]
        asset_compiling_manager_detailed_info = asset_compiling_manager_return_values["detailed_info"]
        asset_registry_return_values = self.is_asset_registry_idle(return_detailed_info=True)
        asset_registry_idle = asset_registry_return_values["idle"]
        asset_registry_detailed_info = asset_registry_return_values["detailed_info"]
        async_loading_return_values = self.is_async_loading_idle(return_detailed_info=True)
        async_loading_idle = async_loading_return_values["idle"]
        async_loading_detailed_info = async_loading_return_values["detailed_info"]
        distance_field_async_queue_return_values = self.is_distance_field_async_queue_idle(return_detailed_info=True)
        distance_field_async_queue_idle = distance_field_async_queue_return_values["idle"]
        distance_field_async_queue_detailed_info = distance_field_async_queue_return_values["detailed_info"]
        pipeline_state_cache_return_values = self.is_pipeline_state_cache_idle(return_detailed_info=True)
        pipeline_state_cache_idle = pipeline_state_cache_return_values["idle"]
        pipeline_state_cache_detailed_info = pipeline_state_cache_return_values["detailed_info"]
        shader_compiling_manager_return_values = self.is_shader_compiling_manager_idle(return_detailed_info=True)
        shader_compiling_manager_idle = shader_compiling_manager_return_values["idle"]
        shader_compiling_manager_detailed_info = shader_compiling_manager_return_values["detailed_info"]
        streaming_manager_return_values = self.is_streaming_manager_idle(return_detailed_info=True)
        streaming_manager_idle = streaming_manager_return_values["idle"]
        streaming_manager_detailed_info = streaming_manager_return_values["detailed_info"]
        streaming_levels_return_values = self.are_streaming_levels_idle(return_detailed_info=True)
        streaming_levels_idle = streaming_levels_return_values["idle"]
        streaming_levels_detailed_info = streaming_levels_return_values["detailed_info"]
        world_partition_streaming_return_values = self.is_world_partition_streaming_idle(return_detailed_info=True)
        world_partition_streaming_idle = world_partition_streaming_return_values["idle"]
        world_partition_streaming_detailed_info = world_partition_streaming_return_values["detailed_info"]

        engine_idle = \
            asset_compiling_manager_idle and \
            asset_registry_idle and \
            async_loading_idle and \
            distance_field_async_queue_idle and \
            pipeline_state_cache_idle and \
            shader_compiling_manager_idle and \
            streaming_manager_idle and \
            streaming_levels_idle and \
            world_partition_streaming_idle

        detailed_info = {
            "asset_compiling_manager": asset_compiling_manager_detailed_info,
            "asset_registry": asset_registry_detailed_info,
            "async_loading": async_loading_detailed_info,
            "distance_field_async_queue": distance_field_async_queue_detailed_info,
            "pipeline_state_cache": pipeline_state_cache_detailed_info,
            "shader_compiling_manager": shader_compiling_manager_detailed_info,
            "streaming_manager": streaming_manager_detailed_info,
            "streaming_levels": streaming_levels_detailed_info,
            "world_partition_streaming": world_partition_streaming_detailed_info}

        if verbose:
            is_distance_field_async_queue_initialized = distance_field_async_queue_detailed_info["is_initialized"]
            is_shader_compiling_manager_initialized = shader_compiling_manager_detailed_info["is_initialized"]
            if not engine_idle or (is_with_editor and not is_distance_field_async_queue_initialized) or (is_with_editor and not is_shader_compiling_manager_initialized):
                spear.log(f"engine_idle = {engine_idle} (is_with_editor = {is_with_editor})")
                spear.log(f"    asset_compiling_manager_idle    = {asset_compiling_manager_idle} (num_remaining_assets = {asset_compiling_manager_detailed_info['num_remaining_assets']})")
                spear.log(f"    asset_registry_idle             = {asset_registry_idle}")
                spear.log(f"    async_loading_idle              = {async_loading_idle}")
                spear.log(f"    distance_field_async_queue_idle = {distance_field_async_queue_idle} (num_outstanding_tasks = {distance_field_async_queue_detailed_info['num_outstanding_tasks']}, is_initialized = {is_distance_field_async_queue_initialized})")
                spear.log(f"    pipeline_state_cache_idle       = {pipeline_state_cache_idle} (num_active_pipeline_precompile_tasks = {pipeline_state_cache_detailed_info['num_active_pipeline_precompile_tasks']}, is_precaching = {pipeline_state_cache_detailed_info['is_precaching']}, num_active_precache_requests = {pipeline_state_cache_detailed_info['num_active_precache_requests']})")
                spear.log(f"    shader_compiling_manager_idle   = {shader_compiling_manager_idle} (num_remaining_jobs = {shader_compiling_manager_detailed_info['num_remaining_jobs']}, is_initialized = {is_shader_compiling_manager_initialized})")
                spear.log(f"    streaming_manager_idle          = {streaming_manager_idle} (num_pending_render_asset_requests = {streaming_manager_detailed_info['num_pending_render_asset_requests']}, num_wanting_resources = {streaming_manager_detailed_info['num_wanting_resources']})")
                spear.log(f"    streaming_levels_idle           = {streaming_levels_idle} (is_game_world = {streaming_levels_detailed_info['is_game_world']}, num_pending_streaming_levels = {len(streaming_levels_detailed_info['pending_streaming_levels'])})")
                for pending_streaming_level in streaming_levels_detailed_info["pending_streaming_levels"]:
                    spear.log(f"        {pending_streaming_level['world_asset_package_name']}:")
                    key_width = max(len(key) for key in pending_streaming_level.keys())
                    for key, value in pending_streaming_level.items():
                        spear.log(f"            {key:<{key_width}} = {value}")
                spear.log(f"    world_partition_streaming_idle  = {world_partition_streaming_idle}")

        if return_detailed_info:
            return {"idle": engine_idle, "detailed_info": detailed_info}
        else:
            return engine_idle

    def wait_for_engine_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.is_engine_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_engine_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.is_engine_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    #
    # Fine-grained functions
    #

    def is_asset_compiling_manager_idle(self, verbose=False, return_detailed_info=False):
        num_remaining_assets = self.cdo.USpAssetCompilingManager.GetNumRemainingAssets()
        asset_compiling_manager_idle = num_remaining_assets == 0
        if verbose:
            spear.log(f"asset_compiling_manager_idle = {asset_compiling_manager_idle} (num_remaining_assets = {num_remaining_assets})")
        if return_detailed_info:
            detailed_info = {"num_remaining_assets": num_remaining_assets}
            return {"idle": asset_compiling_manager_idle, "detailed_info": detailed_info}
        else:
            return asset_compiling_manager_idle

    def is_asset_registry_idle(self, verbose=False, return_detailed_info=False):
        assert self._initialized
        asset_registry_idle = not self._asset_registry.IsLoadingAssets()
        if verbose:
            spear.log(f"asset_registry_idle = {asset_registry_idle}")
        if return_detailed_info:
            detailed_info = {}
            return {"idle": asset_registry_idle, "detailed_info": detailed_info}
        else:
            return asset_registry_idle

    def is_async_loading_idle(self, verbose=False, return_detailed_info=False):
        async_loading_idle = not self._engine_globals_service.is_async_loading()
        if verbose:
            spear.log(f"async_loading_idle = {async_loading_idle}")
        if return_detailed_info:
            detailed_info = {}
            return {"idle": async_loading_idle, "detailed_info": detailed_info}
        else:
            return async_loading_idle

    def is_distance_field_async_queue_idle(self, verbose=False, return_detailed_info=False):
        return_values = self.cdo.USpDistanceFieldAsyncQueue.GetNumOutstandingTasks(as_dict=True)
        num_outstanding_tasks = return_values["ReturnValue"]
        is_initialized = return_values["bIsInitialized"]
        distance_field_async_queue_idle = num_outstanding_tasks == 0
        if verbose:
            spear.log(f"distance_field_async_queue_idle = {distance_field_async_queue_idle} (num_outstanding_tasks = {num_outstanding_tasks}, is_initialized = {is_initialized})")
        if return_detailed_info:
            detailed_info = {
                "num_outstanding_tasks": num_outstanding_tasks,
                "is_initialized": is_initialized}
            return {"idle": distance_field_async_queue_idle, "detailed_info": detailed_info}
        else:
            return distance_field_async_queue_idle

    def is_pipeline_state_cache_idle(self, verbose=False, return_detailed_info=False):
        num_active_pipeline_precompile_tasks = self.cdo.USpPipelineStateCache.GetNumActivePipelinePrecompileTasks()
        is_precaching = self.cdo.USpPipelineStateCache.IsPrecaching()
        num_active_precache_requests = self.cdo.USpPipelineStateCache.NumActivePrecacheRequests()
        pipeline_state_cache_idle = num_active_pipeline_precompile_tasks == 0 and not is_precaching and num_active_precache_requests == 0
        if verbose:
            spear.log(f"pipeline_state_cache_idle = {pipeline_state_cache_idle} (num_active_pipeline_precompile_tasks = {num_active_pipeline_precompile_tasks}, is_precaching = {is_precaching}, num_active_precache_requests = {num_active_precache_requests})")
        if return_detailed_info:
            detailed_info = {
                "num_active_pipeline_precompile_tasks": num_active_pipeline_precompile_tasks,
                "is_precaching": is_precaching,
                "num_active_precache_requests": num_active_precache_requests}
            return {"idle": pipeline_state_cache_idle, "detailed_info": detailed_info}
        else:
            return pipeline_state_cache_idle

    def is_shader_compiling_manager_idle(self, verbose=False, return_detailed_info=False):
        return_values = self.cdo.USpShaderCompilingManager.GetNumRemainingJobs(as_dict=True)
        num_remaining_jobs = return_values["ReturnValue"]
        is_initialized = return_values["bIsInitialized"]
        shader_compiling_manager_idle = num_remaining_jobs == 0
        if verbose:
            spear.log(f"shader_compiling_manager_idle = {shader_compiling_manager_idle} (num_remaining_jobs = {num_remaining_jobs}, is_initialized = {is_initialized})")
        if return_detailed_info:
            detailed_info = {
                "num_remaining_jobs": num_remaining_jobs,
                "is_initialized": is_initialized}
            return {"idle": shader_compiling_manager_idle, "detailed_info": detailed_info}
        else:
            return shader_compiling_manager_idle

    def are_streaming_levels_idle(self, verbose=False, return_detailed_info=False):
        world = self.get_world()
        is_game_world = self.cdo.USpWorld.IsGameWorld(World=spear.to_handle(obj=world))
        streaming_levels = self.cdo.USpWorld.GetStreamingLevels(World=spear.to_handle(obj=world))
        pending_streaming_levels = []
        for streaming_level in streaming_levels:
            world_asset_package_name  = self.cdo.USpLevelStreaming.GetWorldAssetPackageName(LevelStreaming=streaming_level)
            loaded_level_package_name = self.cdo.USpLevelStreaming.GetLoadedLevelPackageName(LevelStreaming=streaming_level)
            should_be_loaded          = self.cdo.USpLevelStreaming.ShouldBeLoaded(LevelStreaming=streaming_level)
            is_level_loaded           = self.cdo.USpLevelStreaming.IsLevelLoaded(LevelStreaming=streaming_level)
            should_be_visible         = self.cdo.USpLevelStreaming.ShouldBeVisible(LevelStreaming=streaming_level)
            is_level_visible          = self.cdo.USpLevelStreaming.IsLevelVisible(LevelStreaming=streaming_level)

            # In game worlds (including PIE), we defer to ULevelStreaming::IsStreamingStatePending. But in editor worlds,
            # IsStreamingStatePending can return true indefinitely, because it requires IsLevelLoaded() == ShouldBeLoaded(),
            # and the editor ignores ShouldBeLoaded(). More specifically, UWorld::LoadSecondaryLevels loads every sublevel when
            # a map is opened in the editor, and ULevelStreaming::DetermineTargetState never unloads a sublevel in a non-game
            # world. So a sublevel that uses the "Blueprint" streaming method (i.e., ULevelStreamingDynamic) is loaded in the
            # editor even though ShouldBeLoaded() returns false. ShouldBeVisible() doesn't have this problem because it returns
            # bShouldBeVisibleInEditor in editor worlds. So in editor worlds, we consider a sublevel to be pending if it isn't
            # loaded yet, if its visibility doesn't match ShouldBeVisible(), or if its loaded package doesn't match its world
            # asset package.
            if is_game_world:
                is_pending = self.cdo.USpLevelStreaming.IsStreamingStatePending(LevelStreaming=streaming_level)
            else:
                is_pending = \
                    not is_level_loaded or \
                    is_level_visible != should_be_visible or \
                    loaded_level_package_name != world_asset_package_name

            if is_pending:
                pending_streaming_levels.append({
                    "world_asset_package_name": world_asset_package_name,
                    "loaded_level_package_name": loaded_level_package_name,
                    "should_be_loaded": should_be_loaded,
                    "is_level_loaded": is_level_loaded,
                    "should_be_visible": should_be_visible,
                    "is_level_visible": is_level_visible})
        streaming_levels_idle = len(pending_streaming_levels) == 0
        if verbose:
            spear.log(f"streaming_levels_idle = {streaming_levels_idle} (is_game_world = {is_game_world}, num_pending_streaming_levels = {len(pending_streaming_levels)})")
            for pending_streaming_level in pending_streaming_levels:
                spear.log(f"    {pending_streaming_level['world_asset_package_name']}:")
                key_width = max(len(key) for key in pending_streaming_level.keys())
                for key, value in pending_streaming_level.items():
                    spear.log(f"        {key:<{key_width}} = {value}")
        if return_detailed_info:
            detailed_info = {
                "is_game_world": is_game_world,
                "pending_streaming_levels": pending_streaming_levels}
            return {"idle": streaming_levels_idle, "detailed_info": detailed_info}
        else:
            return streaming_levels_idle

    def is_streaming_manager_idle(self, verbose=False, return_detailed_info=False):
        num_pending_render_asset_requests = self.cdo.USpStreamingManager.GetNumPendingRenderAssetRequests()
        num_wanting_resources = self.cdo.USpStreamingManager.GetNumWantingResources()
        streaming_manager_idle = num_pending_render_asset_requests == 0 and num_wanting_resources == 0
        if verbose:
            spear.log(f"streaming_manager_idle = {streaming_manager_idle} (num_pending_render_asset_requests = {num_pending_render_asset_requests}, num_wanting_resources = {num_wanting_resources})")
        if return_detailed_info:
            detailed_info = {
                "num_pending_render_asset_requests": num_pending_render_asset_requests,
                "num_wanting_resources": num_wanting_resources}
            return {"idle": streaming_manager_idle, "detailed_info": detailed_info}
        else:
            return streaming_manager_idle

    def is_world_partition_streaming_idle(self, verbose=False, return_detailed_info=False):
        assert self._initialized
        world_partition_streaming_idle = self._world_partition_subsystem.IsAllStreamingCompleted()
        if verbose:
            spear.log(f"world_partition_streaming_idle = {world_partition_streaming_idle}")
        if return_detailed_info:
            detailed_info = {}
            return {"idle": world_partition_streaming_idle, "detailed_info": detailed_info}
        else:
            return world_partition_streaming_idle

    def wait_for_asset_compiling_manager_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.is_asset_compiling_manager_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_asset_compiling_manager_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.is_asset_compiling_manager_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_asset_registry_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.is_asset_registry_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_asset_registry_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.is_asset_registry_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_async_loading_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.is_async_loading_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_async_loading_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.is_async_loading_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_distance_field_async_queue_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.is_distance_field_async_queue_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_distance_field_async_queue_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.is_distance_field_async_queue_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_pipeline_state_cache_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.is_pipeline_state_cache_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_pipeline_state_cache_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.is_pipeline_state_cache_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_shader_compiling_manager_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.is_shader_compiling_manager_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_shader_compiling_manager_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.is_shader_compiling_manager_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_streaming_levels_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.are_streaming_levels_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_streaming_levels_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.are_streaming_levels_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_streaming_manager_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.is_streaming_manager_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_streaming_manager_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.is_streaming_manager_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_world_partition_streaming_idle(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        self._wait_for(func=self.is_world_partition_streaming_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    def wait_for_world_partition_streaming_idle_in_editor_script(self, max_time_seconds=1000.0, log_interval_seconds=1.0):
        assert self._initialized
        yield from self._wait_for_in_editor_script(func=self.is_world_partition_streaming_idle, max_time_seconds=max_time_seconds, log_interval_seconds=log_interval_seconds)

    #
    # Private helper functions
    #

    def _force_update_engine(self):
        # Force update async-loading engine systems in the same order as UMoviePipeline::FlushAsyncEngineSystems()
        world = self.get_world()
        feature_level = self.cdo.USpWorld.GetFeatureLevel(World=spear.to_handle(obj=world))
        self.cdo.USpMaterialInterface.SubmitRemainingJobsForWorld(World=spear.to_handle(obj=world), CompileMode="Background")
        self.cdo.USpStreamingManager.StreamAllResources(TimeLimit=0.1)
        self.cdo.USpLandscapeSubsystem.RegenerateGrass(LandscapeSubsystem=self._landscape_subsystem, bFlushGrass=False, bForceSync=True, bOverrideCameraLocations=True, CameraLocations=[])
        self.cdo.USpRendererModule.LoadPendingVirtualTextureTiles(FeatureLevel=feature_level)

    def _wait_for(self, func, max_time_seconds, log_interval_seconds):
        if hasattr(func, "__qualname__"):
            func_name = func.__qualname__
        elif hasattr(func, "__name__"):
            func_name = func.__name__
        else:
            func_name = type(func).__name__

        engine_service = self.entry_point_caller.engine_service

        spear.log(f"Waiting for {func_name} to return true for up to {max_time_seconds} seconds, logging progress every {log_interval_seconds} seconds...")

        start_time_seconds = time.time()
        last_verbose_time_seconds = start_time_seconds

        # Advance a fixed number of frames so that a capture component initialized in the caller's most recent
        # begin_frame block is fully initialized and rendering before the first idle check (otherwise the first
        # check could observe a premature idle state before the component is rendering).
        num_warmup_frames = 2
        engine_service.step(num_frames=num_warmup_frames)

        # We don't sleep between iterations; each iteration already does bounded work (advancing frames, which lets
        # compilation and streaming finalize, and StreamAllResources(...) blocking briefly), so the loop is self-paced.
        # We require the idle signal to hold for a fixed number of consecutive frames before stopping: each of
        # those frames still runs _force_update_engine(), so if a streamed-in level's primitives become render-stated
        # during one of them, that frame submits their shader jobs and the idle signal resets. Requiring consecutive idle
        # frames is also necessary because some idle checks can observe state that is one frame stale, e.g.,
        # USpStreamingManager::GetNumPendingRenderAssetRequests() reads the streaming state that the engine updates
        # once per frame, so a single idle frame could be reported before the most recent streaming update is visible.
        # We only emit the verbose idle breakdown at most once per log_interval_seconds to avoid spam.
        num_consecutive_idle_frames_required = 2
        num_consecutive_idle_frames = 0
        elapsed_time_seconds = time.time() - start_time_seconds
        while num_consecutive_idle_frames < num_consecutive_idle_frames_required and elapsed_time_seconds < max_time_seconds:

            verbose = time.time() - last_verbose_time_seconds >= log_interval_seconds
            if verbose:
                last_verbose_time_seconds = time.time()

            with engine_service.begin_frame():
                self._force_update_engine()
                idle = func(verbose=verbose)
            with engine_service.end_frame():
                pass

            if idle:
                num_consecutive_idle_frames = num_consecutive_idle_frames + 1
            else:
                num_consecutive_idle_frames = 0

            elapsed_time_seconds = time.time() - start_time_seconds

        success = num_consecutive_idle_frames == num_consecutive_idle_frames_required
        if not success:
            spear.log(f"ERROR: {func_name} never returned true, giving up...")
            assert False

        spear.log(f"Finished waiting for {func_name}, which returned true after {elapsed_time_seconds:.2f} seconds.")

    def _wait_for_in_editor_script(self, func, max_time_seconds, log_interval_seconds):
        if hasattr(func, "__qualname__"):
            func_name = func.__qualname__
        elif hasattr(func, "__name__"):
            func_name = func.__name__
        else:
            func_name = type(func).__name__

        engine_service = self.entry_point_caller.engine_service

        spear.log(f"Waiting for {func_name} to return true for up to {max_time_seconds} seconds, logging progress every {log_interval_seconds} seconds...")

        start_time_seconds = time.time()
        last_verbose_time_seconds = start_time_seconds

        # see _wait_for(...) above for details
        num_warmup_frames = 2
        yield from engine_service.step_in_editor_script(num_frames=num_warmup_frames)

        # see _wait_for(...) above for details
        num_consecutive_idle_frames_required = 2
        num_consecutive_idle_frames = 0
        elapsed_time_seconds = time.time() - start_time_seconds
        while num_consecutive_idle_frames < num_consecutive_idle_frames_required and elapsed_time_seconds < max_time_seconds:

            verbose = time.time() - last_verbose_time_seconds >= log_interval_seconds
            if verbose:
                last_verbose_time_seconds = time.time()

            with engine_service.begin_frame():
                self._force_update_engine()
                idle = func(verbose=verbose)
            yield
            with engine_service.end_frame():
                pass
            yield

            if idle:
                num_consecutive_idle_frames = num_consecutive_idle_frames + 1
            else:
                num_consecutive_idle_frames = 0

            elapsed_time_seconds = time.time() - start_time_seconds

        success = num_consecutive_idle_frames == num_consecutive_idle_frames_required
        if not success:
            spear.log(f"ERROR: {func_name} never returned true, giving up...")
            assert False

        spear.log(f"Finished waiting for {func_name}, which returned true after {elapsed_time_seconds:.2f} seconds.")
