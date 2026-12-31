//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <memory> // std::unique_ptr
#include <string>

#include <CoreGlobals.h>   // GIsEditor, IsAsyncLoading
#include <Engine/Engine.h> // GEngine
#include <Misc/Build.h>    // UE_BUILD_DEBUG, UE_BUILD_DEVELOPMENT, UE_BUILD_SHIPPING, UE_BUILD_TEST
#include <Misc/CoreMisc.h> // IsRunningGame

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/UnrealUtils.h"

#include "SpServices/EntryPointBinder.h"
#include "SpServices/Service.h"

class EngineGlobalsService : public Service
{
public:
    EngineGlobalsService() = delete;
    EngineGlobalsService(CUnrealEntryPointBinder auto* unreal_entry_point_binder)
    {
        SP_LOG_CURRENT_FUNCTION();

        SP_ASSERT(unreal_entry_point_binder);

        //
        // Miscellaneous low-level entry points that interact with Unreal globals and can be called from the
        // worker thread.
        //
        // By calling GIsEditor, IsRunningGame(), etc. below, we are accessing global variables from the worker thread
        // that are set on the game thread, and these global variables are not protected by any synchronization
        // primitive. At first glance, this seems like it would lead to undefined behavior, but in this case it does
        // not, because all RPC server worker threads are created on the game thread after these global variables are
        // set, and therefore there is a formal happens-before relationship between the write operation and subsequent
        // read operations.
        //

        unreal_entry_point_binder->bindFuncToExecuteOnWorkerThread("engine_globals_service", "get_ue_build", []() -> std::string {
            SP_ASSERT(UE_BUILD_DEBUG + UE_BUILD_DEVELOPMENT + UE_BUILD_TEST + UE_BUILD_SHIPPING == 1);
            if (UE_BUILD_DEBUG) {
                return "debug";
            } else if (UE_BUILD_DEVELOPMENT) {
                return "development";
            } else if (UE_BUILD_TEST) {
                return "test";
            } else if (UE_BUILD_SHIPPING) {
                return "shipping";
            } else {
                SP_ASSERT(false);
                return "";
            }
        });

        unreal_entry_point_binder->bindFuncToExecuteOnWorkerThread("engine_globals_service", "is_editor", []() -> bool {
            #if WITH_EDITORONLY_DATA // defined in an auto-generated header
                return GIsEditor;
            #else
                return false;
            #endif
        });

        unreal_entry_point_binder->bindFuncToExecuteOnWorkerThread("engine_globals_service", "is_with_editor", []() -> bool {
            return WITH_EDITOR; // defined in an auto-generated header
        });

        unreal_entry_point_binder->bindFuncToExecuteOnWorkerThread("engine_globals_service", "is_running_game", []() -> bool {
            #if WITH_EDITOR // defined in an auto-generated header
                return IsRunningGame();
            #else
                return true;
            #endif
        });

        //
        // Miscellaneous low-level entry points that interact with Unreal globals and must be called from the
        // game thread.
        //

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("engine_globals_service", "get_engine", []() -> SpHandle {
            return UnrealUtils::toHandle(GEngine);
        });

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("engine_globals_service", "is_async_loading", []() -> bool {
            return IsAsyncLoading();
        });
    }

    ~EngineGlobalsService() override
    {
        SP_LOG_CURRENT_FUNCTION();
    }

    template <CUnrealEntryPointBinder TEntryPointBinder>
    static std::unique_ptr<EngineGlobalsService> create(TEntryPointBinder* unreal_entry_point_binder);
};
