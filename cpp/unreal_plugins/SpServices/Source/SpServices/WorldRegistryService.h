//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <map>
#include <memory>  // std::unique_ptr
#include <ranges>  // std::views::transform
#include <string>
#include <utility> // std::move
#include <vector>

#include <Delegates/IDelegateInstance.h> // FDelegateHandle
#include <Engine/Engine.h>               // GEngine
#include <Engine/World.h>                // UWorld::InitializationValues
#include <Kismet/GameplayStatics.h>
#include <Misc/App.h>                    // FApp::GetDeltaTime

#include "SpCore/Assert.h"
#include "SpCore/Config.h"
#include "SpCore/Log.h"
#include "SpCore/ScopedConsoleVariable.h"
#include "SpCore/SpInitializeWorldManager.h"
#include "SpCore/SpStableNameManager.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

#include "SpServices/EntryPointBinder.h"
#include "SpServices/Service.h"
#include "SpServices/SpTypes.h"

class WorldRegistryService : public Service
{
public:
    WorldRegistryService() = delete;
    WorldRegistryService(CUnrealEntryPointBinder auto* unreal_entry_point_binder)
    {
        SP_LOG_CURRENT_FUNCTION();

        SP_ASSERT(unreal_entry_point_binder);

        post_world_initialization_handle_ = FWorldDelegates::OnPostWorldInitialization.AddRaw(this, &WorldRegistryService::postWorldInitializationHandler);
        world_initialized_actors_handle_ = FWorldDelegates::OnWorldInitializedActors.AddRaw(this, &WorldRegistryService::worldInitializedActorsHandler);
        world_cleanup_handle_ = FWorldDelegates::OnWorldCleanup.AddRaw(this, &WorldRegistryService::worldCleanupHandler);

        //
        // All entry points execute on the game thread, so their order relative to level changes (e.g., OpenLevel(...)
        // or LoadLevel(...)) and world delegates is well-defined. Only worlds that are both initialized and registered
        // are visible to the client, where initialized and registered are defined as follows. A world is initialized
        // once it is ready for the client to interact with it (immediately for editor worlds, and after BeginPlay and
        // any deferred initialization work that must happen after BeginPlay for game worlds). A world is registered by
        // default, it becomes unregistered when the client calls "unregister_world" (e.g., before destroying the world
        // via OpenLevel(...)), and it becomes registered again when the client calls "register_worlds". We never remove
        // a world from world_descs_ until UE cleans it up in worldCleanupHandler(...), so the client can always recover
        // from a prematurely unregistered world that was never destroyed (e.g., if an exception occurred after calling
        // "unregister_world" but before calling OpenLevel(...)).
        //

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("world_registry_service", "register_worlds", [this]() -> void {
            for (auto& [name, desc] : world_descs_) {
                if (!desc.is_registered_internal_) {
                    SP_LOG("Marking world as registered: ", name);
                    desc.is_registered_internal_ = true;
                }
            }
        });

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("world_registry_service", "unregister_world", [this](SpHandle& world) -> void {
            UWorld* world_ptr = UnrealUtils::toPtr<UWorld>(world);
            SP_ASSERT(world_ptr);
            std::string name = Unreal::toStdString(world_ptr->GetPathName());
            SP_ASSERT(Std::containsKey(world_descs_, name));

            SP_LOG_CURRENT_FUNCTION();
            SP_LOG("Marking world as unregistered: ", name);
            world_descs_.at(name).is_registered_internal_ = false;
        });

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("world_registry_service", "get_world_descs", [this]() -> std::map<std::string, SpWorldDesc> {
            std::map<std::string, SpWorldDesc> world_descs;
            for (auto& [name, desc] : world_descs_) {
                if (desc.is_initialized_internal_ && desc.is_registered_internal_) {
                    Std::insert(world_descs, name, desc);
                }
            }
            return world_descs;
        });
    }

    ~WorldRegistryService() override
    {
        SP_LOG_CURRENT_FUNCTION();

        FWorldDelegates::OnPostWorldInitialization.Remove(post_world_initialization_handle_);
        FWorldDelegates::OnWorldInitializedActors.Remove(world_initialized_actors_handle_);
        FWorldDelegates::OnWorldCleanup.Remove(world_cleanup_handle_);

        post_world_initialization_handle_.Reset();
        world_initialized_actors_handle_.Reset();
        world_cleanup_handle_.Reset();
    }

    template <CUnrealEntryPointBinder TEntryPointBinder>
    static std::unique_ptr<WorldRegistryService> create(TEntryPointBinder* unreal_entry_point_binder);

private:
    void postWorldInitializationHandler(UWorld* world, const UWorld::InitializationValues initialization_values)
    {
        SP_ASSERT(world);

        SP_LOG_CURRENT_FUNCTION();

        // if not a preview world (e.g., the StaticMesh viewer in the editor) and if not a short-lived temporary world (e.g., during application startup)
        if (!world->IsPreviewWorld() && GEngine->GetWorldContextFromWorld(world)) {
            SP_ASSERT(world->IsEditorWorld() || world->IsGameWorld());

            std::string name = Unreal::toStdString(world->GetPathName());
            SP_ASSERT(!Std::containsKey(world_descs_, name));

            SpWorldDesc desc;
            desc.world_ = UnrealUtils::toHandle(world);
            desc.world_id_ = current_world_id_++;
            desc.is_editor_world_ = world->IsEditorWorld();
            desc.is_game_world_ = world->IsGameWorld();
            desc.is_initialized_internal_ = world->IsEditorWorld(); // editor worlds never BeginPlay, so they're initialized immediately
            desc.is_registered_internal_ = true;
            desc.world_begin_play_handle_ = world->OnWorldBeginPlay.AddLambda([this, world]() {
                worldBeginPlayHandler(world);
            });

            SP_LOG("Tracking world and marking as registered: ", name);
            Std::insert(world_descs_, name, desc);
        }
    }

    void worldInitializedActorsHandler(const FActorsInitializedParams& params)
    {
        SP_LOG_CURRENT_FUNCTION();

        UWorld* world = params.World;
        SP_ASSERT(world);

        bool spawn_stable_name_manager = true;
        if (Config::isInitialized()) {
            spawn_stable_name_manager = Config::get<bool>("SP_SERVICES.WORLD_REGISTRY_SERVICE.SPAWN_SP_STABLE_NAME_MANAGER");
        }

        // We spawn a ASpStableNameManager if:
        //   - the config system is uninitialized or it is initialized and the flag tells us we can spawn; AND
        //   - we're not in a preview world and not in a short-lived temporary world (e.g., during application startup); AND
        //   - we're in a PIE game world or a standalone game world; AND
        //   - there isn't already a ASpStableNameManager in the world.

        if (spawn_stable_name_manager) {
            if (!world->IsPreviewWorld() && GEngine->GetWorldContextFromWorld(world)) {
                SP_ASSERT(world->IsEditorWorld() || world->IsGameWorld());
                if (world->IsGameWorld()) {
                    std::vector<ASpStableNameManager*> sp_stable_name_managers = UnrealUtils::findActorsByType<ASpStableNameManager>(world);
                    if (sp_stable_name_managers.empty()) {
                        AActor* sp_stable_name_manager = world->SpawnActor<ASpStableNameManager>();
                        UnrealUtils::setStableName(sp_stable_name_manager, "__SP_STABLE_NAME_MANAGER__");
                    }
                }
            }
        }
    }

    void worldCleanupHandler(UWorld* world, bool session_ended, bool cleanup_resources)
    {
        SP_ASSERT(world);

        SP_LOG_CURRENT_FUNCTION();

        std::string name = Unreal::toStdString(world->GetPathName());

        if (Std::containsKey(world_descs_, name)) {
            SpWorldDesc& desc = world_descs_.at(name);
            world->OnWorldBeginPlay.Remove(desc.world_begin_play_handle_);
            desc.world_begin_play_handle_.Reset();

            SP_LOG("Untracking world: ", name);
            Std::remove(world_descs_, name);
        }

        //
        // If we're the last world to get cleaned up, then destroying the world's ScopedConsoleVariable restores
        // r.SkylightUpdateEveryFrame.
        //

        if (Std::containsKey(skylight_states_, name)) {
            Std::remove(skylight_states_, name);
        }
    }

    void worldBeginPlayHandler(UWorld* world)
    {
        SP_ASSERT(world);

        SP_LOG_CURRENT_FUNCTION();

        std::string name = Unreal::toStdString(world->GetPathName());
        SP_ASSERT(Std::containsKey(world_descs_, name));
        SpWorldDesc& desc = world_descs_.at(name);

        //
        // Override game paused. Unreal calls BeginPlay() on all actors in the world before broadcasting
        // OnWorldBeginPlay (see UWorld::BeginPlay() in Engine/Source/Runtime/Engine/Private/World.cpp), so any
        // ASpInitializeWorldManager has already applied its own override, and we don't override it.
        //

        if (Config::get<bool>("SP_SERVICES.WORLD_REGISTRY_SERVICE.OVERRIDE_GAME_PAUSED")) {
            std::vector<ASpInitializeWorldManager*> sp_initialize_world_managers = UnrealUtils::findActorsByType<ASpInitializeWorldManager>(world);
            bool initialize_world_manager_overrides_game_paused = Std::any(
                sp_initialize_world_managers |
                std::views::transform([](ASpInitializeWorldManager* sp_initialize_world_manager) -> bool { return sp_initialize_world_manager->bOverrideGamePaused; }));

            if (initialize_world_manager_overrides_game_paused) {
                SP_LOG("    Not overriding game paused for world because an ASpInitializeWorldManager has already overridden it: ", name);
                SP_LOG("    Current game paused: ", UGameplayStatics::IsGamePaused(world));

            } else {
                bool game_paused = Config::get<bool>("SP_SERVICES.WORLD_REGISTRY_SERVICE.GAME_PAUSED");

                SP_LOG("    Overriding game paused for world: ", name);
                SP_LOG("    Old game paused: ", UGameplayStatics::IsGamePaused(world));
                SP_LOG("    New game paused: ", game_paused);

                UGameplayStatics::SetGamePaused(world, game_paused);
            }
        }

        //
        // Force skylight update for game worlds. This is necessary to work around an intermittent bug where
        // some scenes sometimes appear too dark in standalone macOS builds.
        //

        if (desc.is_game_world_) {
            bool force_skylight_update = true;
            float max_duration_seconds = 1.0f;

            if (Config::isInitialized()) {
                force_skylight_update = Config::get<bool>("SP_SERVICES.WORLD_REGISTRY_SERVICE.FORCE_SKYLIGHT_UPDATE");
                max_duration_seconds = Config::get<float>("SP_SERVICES.WORLD_REGISTRY_SERVICE.FORCE_SKYLIGHT_UPDATE_MAX_DURATION_SECONDS");
            }

            if (force_skylight_update) {
                if (skylight_states_.empty()) {
                    SP_LOG("    Forcing skylight updates every frame for ", max_duration_seconds, " seconds...");
                }

                SkylightState skylight_state;
                skylight_state.remaining_seconds_ = max_duration_seconds;
                bool verbose = true;
                skylight_state.scoped_console_variable_ = ScopedConsoleVariable("r.SkylightUpdateEveryFrame", 1, verbose);
                Std::insert(skylight_states_, name, std::move(skylight_state)); // in this case is_initialized_internal_ will be set in beginFrame()
            } else {
                SP_LOG("    Marking world as initialized: ", name);
                desc.is_initialized_internal_ = true;
            }
        } else {
            SP_LOG("    Marking world as initialized: ", name);
            desc.is_initialized_internal_ = true;
        }
    }

    void beginFrame() override
    {
        Service::beginFrame();

        //
        // Track how long we've been updating the skylight, and mark each world whose skylight update has
        // finished as initialized. worldCleanupHandler(...) removes a world from world_descs_ and skylight_states_
        // together, so every world in skylight_states_ is guaranteed to be in world_descs_. Removing a world from
        // skylight_states_ destroys its ScopedConsoleVariable, so r.SkylightUpdateEveryFrame is restored when the
        // last world is removed.
        //

        if (!skylight_states_.empty()) {
            float delta_seconds = FApp::GetDeltaTime();

            std::vector<std::string> completed;
            for (auto& [name, skylight_state] : skylight_states_) {
                skylight_state.remaining_seconds_ -= delta_seconds;
                if (skylight_state.remaining_seconds_ <= 0.0f) {
                    completed.push_back(name);
                }
            }

            if (!completed.empty()) {
                SP_LOG_CURRENT_FUNCTION();
            }

            for (const auto& name : completed) {
                Std::remove(skylight_states_, name);
                SP_ASSERT(Std::containsKey(world_descs_, name));

                SP_LOG("    Marking world as initialized: ", name);
                world_descs_.at(name).is_initialized_internal_ = true;
            }
        }
    }

    struct SkylightState
    {
        float remaining_seconds_ = 0.0f;
        ScopedConsoleVariable scoped_console_variable_;
    };

    int64_t current_world_id_ = 1;
    std::map<std::string, SpWorldDesc> world_descs_;
    std::map<std::string, SkylightState> skylight_states_;

    FDelegateHandle post_world_initialization_handle_;
    FDelegateHandle world_initialized_actors_handle_;
    FDelegateHandle world_cleanup_handle_;
};
