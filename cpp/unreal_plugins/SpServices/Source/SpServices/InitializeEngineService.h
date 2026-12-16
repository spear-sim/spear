//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <memory> // std::unique_ptr
#include <string>
#include <vector>

#include <AI/NavigationSystemBase.h>
#include <Engine/Engine.h>                       // GEngine
#include <GameMapsSettings.h>
#include <GenericPlatform/GenericPlatformFile.h> // IPakFile
#include <Misc/App.h>
#include <Misc/CoreDelegates.h>
#include <NavMesh/RecastNavMesh.h>
#include <PhysicsEngine/PhysicsSettings.h>
#include <ShowFlags.h>                           // EShowFlagInitMode, FEngineShowFlags
#include <UObject/UObjectGlobals.h>              // GetMutableDefault

#if WITH_EDITOR // defined in an auto-generated header
    #include <Settings/LevelEditorViewportSettings.h>
#endif

#include "SpCore/Config.h"
#include "SpCore/Log.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

#include "SpServices/Service.h"

class InitializeEngineService : public Service
{
public:
    InitializeEngineService()
    {
        SP_LOG_CURRENT_FUNCTION();

        // Mount PAK files. PAK files in default locations are mounted before SpCore::StartupModule(), so
        // there is no danger of attempting to mount PAK files too early. See the function below for guidance
        // on how to set pak_order in Engine/Source/Runtime/PakFile/Private/IPlatformFilePak.cpp.
        //
        //     int32 FPakPlatformFile::GetPakOrderFromPakFilePath(const FString& PakFilePath)
        //     {
        //         if (PakFilePath.StartsWith(FString::Printf(TEXT("%sPaks/%s-"), *FPaths::ProjectContentDir(), FApp::GetProjectName())))
        //             return 4;
        //         else if (PakFilePath.StartsWith(FPaths::ProjectContentDir()))
        //             return 3;
        //         else if (PakFilePath.StartsWith(FPaths::EngineContentDir()))
        //             return 2;
        //         else if (PakFilePath.StartsWith(FPaths::ProjectSavedDir()))
        //             return 1;
        //         return 0;
        //     }

        if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.MOUNT_PAK_FILES") && FCoreDelegates::MountPak.IsBound()) {
            std::vector<std::string> pak_files = Config::get<std::vector<std::string>>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.PAK_FILES");
            int32 pak_order = 0;

            SP_LOG("    Mounting PAK files...");
            for (auto& pak_file : pak_files) {
                SP_LOG("    Mounting PAK file: ", pak_file);
                IPakFile* pak = FCoreDelegates::MountPak.Execute(Unreal::toFString(pak_file), pak_order);
                SP_ASSERT(pak);
            }
        }

        // Override default game map settings. We want to do this early enough to avoid loading the default map
        // specified in Unreal's config system, but late enough that the UGameMapSettings default object has
        // already been initialized.

        if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.OVERRIDE_GAME_DEFAULT_MAP")) {
            std::string game_default_map = Config::get<std::string>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.GAME_DEFAULT_MAP");

            SP_LOG("    Overriding game default map...");
            SP_LOG("    Old game default map: ", Unreal::toStdString(UGameMapsSettings::GetGameDefaultMap()));

            UGameMapsSettings::SetGameDefaultMap(Unreal::toFString(game_default_map));

            SP_LOG("    New game default map: ", Unreal::toStdString(UGameMapsSettings::GetGameDefaultMap()));
        }

        if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.OVERRIDE_GLOBAL_DEFAULT_GAME_MODE")) {
            std::string global_default_game_mode = Config::get<std::string>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.GLOBAL_DEFAULT_GAME_MODE");

            SP_LOG("    Overriding global default game mode...");
            SP_LOG("    Old global default game mode: ", Unreal::toStdString(UGameMapsSettings::GetGlobalDefaultGameMode()));

            UGameMapsSettings::SetGlobalDefaultGameMode(Unreal::toFString(global_default_game_mode));

            SP_LOG("    New global default game mode: ", Unreal::toStdString(UGameMapsSettings::GetGlobalDefaultGameMode()));
        }

        #if WITH_EDITORONLY_DATA // defined in an auto-generated header
            if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.OVERRIDE_EDITOR_STARTUP_MAP")) {
                std::string editor_startup_map = Config::get<std::string>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.EDITOR_STARTUP_MAP");

                UGameMapsSettings* game_maps_settings = GetMutableDefault<UGameMapsSettings>();
                SP_ASSERT(game_maps_settings);

                SP_LOG("    Overriding editor startup map...");
                SP_LOG("    Old editor startup map: ", Unreal::toStdString(game_maps_settings->EditorStartupMap.GetLongPackageName()));

                game_maps_settings->EditorStartupMap = Unreal::toFString(editor_startup_map);

                SP_LOG("    New editor startup map: ", Unreal::toStdString(game_maps_settings->EditorStartupMap.GetLongPackageName()));
            }
        #endif

        //
        // Override the "Rendering" show flag in all level editor viewports. ViewportService.set_viewport_rendering_enabled(...)
        // disables this show flag in the editor, and the level editor saves each viewport's show flags to
        // EditorPerProjectUserSettings.ini (see SLevelViewport::SaveConfig(...)). So if a user forgets to re-enable
        // rendering before exiting the editor, the viewport would be blank in all subsequent editor sessions. We can do
        // this here because services are constructed in an OnPostEngineInit handler, which runs before the level editor
        // creates its viewports and applies each viewport's saved show flags (see SLevelViewport::ConstructLevelEditorViewportClient(...)).
        // We default to enabling the show flag if the config system is uninitialized.
        //

        #if WITH_EDITOR // defined in an auto-generated header
            bool override_editor_viewport_rendering_show_flag = true;
            bool editor_viewport_rendering_show_flag = true;

            if (Config::isInitialized()) {
                override_editor_viewport_rendering_show_flag = Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.OVERRIDE_EDITOR_VIEWPORT_RENDERING_SHOW_FLAG");
                editor_viewport_rendering_show_flag = Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.EDITOR_VIEWPORT_RENDERING_SHOW_FLAG");
            }

            if (override_editor_viewport_rendering_show_flag) {
                ULevelEditorViewportSettings* level_editor_viewport_settings = GetMutableDefault<ULevelEditorViewportSettings>();
                SP_ASSERT(level_editor_viewport_settings);

                // PerInstanceSettings is a private member variable on ULevelEditorViewportSettings, but it
                // is accessible through Unreal's property system, so we can still get and set it.
                SpPropertyDesc property_desc = UnrealUtils::resolveProperty(level_editor_viewport_settings, "PerInstanceSettings");
                TArray<FLevelEditorViewportInstanceSettingsKeyValuePair>* per_instance_settings = static_cast<TArray<FLevelEditorViewportInstanceSettingsKeyValuePair>*>(property_desc.value_ptr_);
                SP_ASSERT(per_instance_settings);

                // Mimic SLevelViewport::ConstructLevelEditorViewportClient(...), which leaves the default
                // show flags unmodified if the saved string is empty.
                auto set_rendering_show_flag = [](const FString& config_name, const std::string& show_flags_name, FString& show_flags_string, EShowFlagInitMode show_flag_init_mode, bool new_rendering) -> void {
                    if (!show_flags_string.IsEmpty()) {
                        FEngineShowFlags show_flags(show_flag_init_mode);
                        show_flags.SetFromString(*show_flags_string);

                        bool old_rendering = show_flags.Rendering;

                        if (new_rendering != old_rendering) {
                            SP_LOG("    Overriding Rendering show flag for viewport: ", Unreal::toStdString(config_name), " (", show_flags_name, ")");
                            SP_LOG("    Old Rendering show flag:                     ", old_rendering);

                            show_flags.SetRendering(new_rendering);
                            show_flags_string = show_flags.ToString();

                            SP_LOG("    New Rendering show flag:                     ", new_rendering);
                        }
                    }
                };

                for (auto& per_instance_setting : *per_instance_settings) {
                    set_rendering_show_flag(per_instance_setting.ConfigName, "EditorShowFlagsString", per_instance_setting.ConfigSettings.EditorShowFlagsString, ESFIM_Editor, editor_viewport_rendering_show_flag);
                    set_rendering_show_flag(per_instance_setting.ConfigName, "GameShowFlagsString", per_instance_setting.ConfigSettings.GameShowFlagsString, ESFIM_Game, editor_viewport_rendering_show_flag);
                }
            }
        #endif

        //
        // Override benchmarking and fixed delta time
        //

        if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.OVERRIDE_BENCHMARKING")) {
            bool benchmarking = Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.BENCHMARKING");

            SP_LOG("    Overriding benchmarking...");
            SP_LOG("    Old benchmarking: ", FApp::IsBenchmarking());

            FApp::SetBenchmarking(benchmarking);

            SP_LOG("    New benchmarking: ", FApp::IsBenchmarking());
        }

        if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.OVERRIDE_FIXED_DELTA_TIME")) {
            float fixed_delta_time = Config::get<float>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.FIXED_DELTA_TIME");

            SP_LOG("    Overriding fixed delta time...");
            SP_LOG("    Old fixed delta time: ", FApp::GetFixedDeltaTime());

            FApp::SetFixedDeltaTime(fixed_delta_time);

            SP_LOG("    New fixed delta time: ", FApp::GetFixedDeltaTime());
        }

        //
        // Override physics settings
        //

        if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.OVERRIDE_PHYSICS_SETTINGS")) {
            std::string physics_settings_str = Config::get<std::string>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.PHYSICS_SETTINGS_STRING");

            UPhysicsSettings* physics_settings = UPhysicsSettings::Get();
            SP_ASSERT(physics_settings);

            SP_LOG("    Overriding physics settings...");
            SP_LOG("    Old physics settings: ");
            SP_LOG_NO_PREFIX(UnrealUtils::getObjectPropertiesAsString(physics_settings));

            UnrealUtils::setObjectPropertiesFromString(physics_settings, physics_settings_str);

            SP_LOG("    New physics settings: ");
            SP_LOG_NO_PREFIX(UnrealUtils::getObjectPropertiesAsString(physics_settings));

            // validate
            if (FApp::IsBenchmarking() && physics_settings->bSubstepping) {
                double max_fixed_delta_time = physics_settings->MaxSubstepDeltaTime*physics_settings->MaxSubsteps;

                SP_LOG("    Validating physics settings...");
                SP_LOG("    Current fixed delta time:         ", FApp::GetFixedDeltaTime());
                SP_LOG("    Maximum allowed fixed delta time: ", max_fixed_delta_time);

                SP_ASSERT(FApp::GetFixedDeltaTime() <= max_fixed_delta_time);
            }
        }

        //
        // Override navigation settings. We need GEngine to be initialized, which is guaranteed because
        // services are constructed in an OnPostEngineInit handler (see SpServices::postEngineInitHandler()).
        //

        if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.OVERRIDE_NAVIGATION_SYSTEM_DEFAULT_OBJECT")) {
            std::string navigation_system_default_object_str = Config::get<std::string>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.NAVIGATION_SYSTEM_DEFAULT_OBJECT_STRING");

            SP_ASSERT(GEngine);

            UNavigationSystemBase* navigation_system_default_object = nullptr;
            if (GEngine->NavigationSystemClass.Get()) {
                navigation_system_default_object = GetMutableDefault<UNavigationSystemBase>(GEngine->NavigationSystemClass.Get());
            } else {
                navigation_system_default_object = GetMutableDefault<UNavigationSystemBase>();
            }
            SP_ASSERT(navigation_system_default_object);

            SP_LOG("    Overriding navigation system default object...");
            SP_LOG("    Old navigation system default object: ");
            SP_LOG_NO_PREFIX(UnrealUtils::getObjectPropertiesAsString(navigation_system_default_object));

            UnrealUtils::setObjectPropertiesFromString(navigation_system_default_object, navigation_system_default_object_str);

            SP_LOG("    New navigation system default object: ");
            SP_LOG_NO_PREFIX(UnrealUtils::getObjectPropertiesAsString(navigation_system_default_object));
        }

        if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.OVERRIDE_RECAST_NAV_MESH_DEFAULT_OBJECT")) {
            std::string recast_nav_mesh_default_object_str = Config::get<std::string>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.RECAST_NAV_MESH_DEFAULT_OBJECT_STRING");

            ARecastNavMesh* recast_nav_mesh_default_object = GetMutableDefault<ARecastNavMesh>();

            SP_LOG("    Overriding ARecastNavMesh default object...");
            SP_LOG("    Old ARecastNavMesh default object: ");
            SP_LOG_NO_PREFIX(UnrealUtils::getObjectPropertiesAsString(recast_nav_mesh_default_object));

            UnrealUtils::setObjectPropertiesFromString(recast_nav_mesh_default_object, recast_nav_mesh_default_object_str);

            SP_LOG("    New ARecastNavMesh default object: ");
            SP_LOG_NO_PREFIX(UnrealUtils::getObjectPropertiesAsString(recast_nav_mesh_default_object));
        }
    }

    ~InitializeEngineService() override
    {
        SP_LOG_CURRENT_FUNCTION();

        if (Config::get<bool>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.MOUNT_PAK_FILES") && FCoreDelegates::OnUnmountPak.IsBound()) {
            std::vector<std::string> pak_files = Config::get<std::vector<std::string>>("SP_SERVICES.INITIALIZE_ENGINE_SERVICE.PAK_FILES");

            SP_LOG("    Unmounting PAK files...");
            for (auto& pak_file : pak_files) {
                SP_LOG("    Unmounting PAK file: ", pak_file);
                bool success = FCoreDelegates::OnUnmountPak.Execute(Unreal::toFString(pak_file));
                SP_ASSERT(success);
            }
        }
    }

    static std::unique_ptr<InitializeEngineService> create();
};
