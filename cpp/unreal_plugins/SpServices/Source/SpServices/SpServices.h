//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <memory> // std::unique_ptr

#include <Delegates/IDelegateInstance.h> // FDelegateHandle
#include <HAL/Platform.h>                // SPSERVICES_API
#include <Modules/ModuleInterface.h>

#include "SpServices/EntryPointBinder.h"
#include "SpServices/RpcServer.h"

// RpcService
class RpcService;

// EngineService
template <CEntryPointBinder TEntryPointBinder>
class EngineService;

// Services that don't require a reference to EngineService
class EditorSceneOutlinerService;
class InitializeEngineService;

// Services that require a reference to EngineService
class DebugService;
class EngineGlobalsService;
class EnhancedInputService;
class InputService;
class SharedMemoryService;
class UnrealService_0;
class UnrealService_1;
class WorldRegistryService;

// Services that require a reference to EngineService and SharedMemoryService
class NavigationService;
class SpFuncService;

class SPSERVICES_API SpServices : public IModuleInterface // SPSERVICES_API is needed here so other modules can access our services
{
public:
    // MSVC instantiates the implicit special member functions of a dllexport class in every translation unit that
    // includes its header, which requires our services to be complete types. So we define these functions in the
    // corresponding cpp file where our services are complete.
    SpServices();
    ~SpServices() override;

    void StartupModule() override;
    void ShutdownModule() override;

    // Other modules that implement their own services also need engine_service_ (and our other services) to be
    // valid, but we can't guarantee whether our OnPostEngineInit handler or theirs will run first. So other modules
    // should also call requestInitialize() before accessing engine_service_, and whichever handler runs first is the
    // one that actually performs the initialization.

    void requestInitialize();
    void terminate();
    bool isInitialized() const;

    // RpcService
    std::unique_ptr<RpcService> rpc_service_;

    // EngineService
    std::unique_ptr<EngineService<RpcServer>> engine_service_;

    // Services that don't require a reference to EngineService
    std::unique_ptr<EditorSceneOutlinerService> editor_scene_outliner_service_;
    std::unique_ptr<InitializeEngineService> initialize_engine_service_;

    // Services that require a reference to EngineService
    std::unique_ptr<DebugService> debug_service_;
    std::unique_ptr<EngineGlobalsService> engine_globals_service_;
    std::unique_ptr<EnhancedInputService> enhanced_input_service_;
    std::unique_ptr<InputService> input_service_;
    std::unique_ptr<SharedMemoryService> shared_memory_service_;
    std::unique_ptr<UnrealService_0> unreal_service_0_;
    std::unique_ptr<UnrealService_1> unreal_service_1_;
    std::unique_ptr<WorldRegistryService> world_registry_service_;

    // Services that require a reference to EngineService and SharedMemoryService
    std::unique_ptr<NavigationService> navigation_service_;
    std::unique_ptr<SpFuncService> sp_func_service_;

private:
    void postEngineInitHandler();
    void enginePreExitHandler();

    FDelegateHandle post_engine_init_handle_;
    FDelegateHandle engine_pre_exit_handle_;

    bool initialized_ = false;
};
