//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <map>
#include <string>

#include <Containers/UnrealString.h>        // FString
#include <Engine/Engine.h>                  // GEngine
#include <Engine/LevelStreamingDynamic.h>
#include <Engine/World.h>                   // FActorSpawnParameters
#include <GameFramework/GameModeBase.h>
#include <GameFramework/Pawn.h>
#include <GameFramework/PlayerController.h>
#include <HAL/Platform.h>                   // int32, uint64
#include <Kismet/GameplayStatics.h>
#include <Math/Color.h>
#include <Math/ColorList.h>
#include <Math/Rotator.h>
#include <Math/Vector.h>
#include <Misc/CoreDelegates.h>
#include <Templates/SubclassOf.h>
#include <UObject/ObjectMacros.h>           // GENERATED_BODY, UCLASS, UFUNCTION
#include <UObject/ObjectPtr.h>
#include <UObject/WeakObjectPtrTemplates.h> // TWeakObjectPtr

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

#include "SpUnrealTypes/SpDebugCameraController.h"
#include "SpUnrealTypes/SpPlayerController.h"
#include "SpUnrealTypes/SpSpectatorPawn.h"

#include "SpGameMode.generated.h"

class IPakFile;

// This class has two distinct responsibilities. First, it is responsible for setting AGameModeBase::DefaultPawnClass
// and AGameModeBase::PlayerControllerClass. We need to set these classes in a game mode so we can implement
// custom spectator pawn behavior in the SpearSim executable. After defining our game mode, it can be
// specified to Unreal in DefaultEngine.ini, or set very early in the application's life cycle (see SpServices/InitializeEngineService.h),
// or specified when loading a new map. Second, AGameModeBase is one of a few classes in the Unreal class
// hierarchy that can have UFUNCTION(Exec) methods for responding to Unreal console commands. So we use this
// class as a central entry point for Unreal console commands. Note that UFUNCTION(Exec) methods will only
// execute when the game is running, either in standalone mode or in play-in-editor mode. To respond to
// console commands when only the editor is running, we need to use SpUnrealEdEngine::Exec(...).

UCLASS()
class ASpGameMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    ASpGameMode()
    {
        SP_LOG_CURRENT_FUNCTION();

        DefaultPawnClass = ASpSpectatorPawn::StaticClass();
        PlayerControllerClass = ASpPlayerController::StaticClass();
    }

    ~ASpGameMode() override
    {
        SP_LOG_CURRENT_FUNCTION();
    }

    // AGameModeBase interface
    void PostLogin(APlayerController* new_player) override
    {
        SP_LOG_CURRENT_FUNCTION();

        AGameModeBase::PostLogin(new_player);

        SP_ASSERT(GetWorld());
        SP_ASSERT(new_player);

        // Try to set the stable name for the DefaultPawnClass instance so we can find it later. We only do this
        // if the pawn is non-null (it is possible for pawn to be null if we press "Simulate" in the editor).
        APawn* pawn = new_player->GetPawn();
        if (pawn) {
            UnrealUtils::trySetStableName(pawn, "__SP_DEFAULT_PAWN__");
        }

        // Spawn custom debug camera.
        FActorSpawnParameters actor_spawn_parameters;
        actor_spawn_parameters.Instigator = new_player->GetInstigator();
        sp_debug_camera_controller_ = GetWorld()->SpawnActor<ASpDebugCameraController>(actor_spawn_parameters);
    }

private:
    UFUNCTION(Exec)
    void SpAddOnScreenDebugMessage(uint64 Key, float TimeToDisplay, const FString& DisplayColor, const FString& DebugMessage) const
    {
        SP_ASSERT(GEngine);

        // Note that GEngine->AddOnScreenDebugMessage(...) is only available when the game is running, either in
        // standalone mode or in play-in-editor mode. But in practice this is not an issue, because UFUNCTION(Exec)
        // methods only execute when the game is running anyway.
        std::string display_color_str = Unreal::toStdString(DisplayColor.ToLower());
        std::string debug_message_str = SP_LOG_GET_PREFIX() + Unreal::toStdString(DebugMessage);
        GEngine->AddOnScreenDebugMessage(Key, TimeToDisplay, GColorList.GetFColorByName(Unreal::toTCharPtr(display_color_str)), Unreal::toFString(debug_message_str));
    }

    UFUNCTION(Exec)
    void SpMountPak(const FString& PakFile) const
    {
        SP_ASSERT(FCoreDelegates::MountPak.IsBound());
        int32 pak_order = 0;
        IPakFile* pak_file = FCoreDelegates::MountPak.Execute(PakFile, pak_order);
        SP_ASSERT(pak_file);
    }

    UFUNCTION(Exec)
    void SpUnmountPak(const FString& PakFile) const
    {
        SP_ASSERT(FCoreDelegates::OnUnmountPak.IsBound());
        bool success = FCoreDelegates::OnUnmountPak.Execute(PakFile);
        SP_ASSERT(success);
    }

    UFUNCTION(Exec)
    void SpLoadStreamLevel(const FString& LevelName) const
    {
        SP_ASSERT(GetWorld());
        bool make_visible_after_load = true;
        bool should_block_on_load = true;
        // We use createFName(...) because UE converts LevelName back to a string and matches it as a suffix of each
        // streaming level's package name, so LevelName might not be a registered name.
        UGameplayStatics::LoadStreamLevel(GetWorld(), Unreal::createFName(LevelName), make_visible_after_load, should_block_on_load, FLatentActionInfo());
    }

    UFUNCTION(Exec)
    void SpUnloadStreamLevel(const FString& LevelName) const
    {
        SP_ASSERT(GetWorld());
        bool should_block_on_unload = true;
        // We use createFName(...) because UE converts LevelName back to a string and matches it as a suffix of each
        // streaming level's package name, so LevelName might not be a registered name.
        UGameplayStatics::UnloadStreamLevel(GetWorld(), Unreal::createFName(LevelName), FLatentActionInfo(), should_block_on_unload);
    }

    UFUNCTION(Exec)
    void SpLoadLevelInstance(const FString& LevelName)
    {
        SP_ASSERT(GetWorld());
        std::string level_name = Unreal::toStdString(LevelName);
        SP_LOG("Loading: ", level_name);

        bool success = false;
        ULevelStreamingDynamic* level_instance = ULevelStreamingDynamic::LoadLevelInstance(GetWorld(), LevelName, FVector::ZeroVector, FRotator::ZeroRotator, success);

        if (success) {
            SP_ASSERT(level_instance);
            Std::insert(level_instances_, level_name, level_instance);
        } else {
            SP_ASSERT(!level_instance);
            SP_LOG("WARNING: Load unsuccessful: ", level_name);
        }
    }

    UFUNCTION(Exec)
    void SpUnloadLevelInstance(const FString& LevelName)
    {
        SP_ASSERT(GetWorld());
        std::string level_name = Unreal::toStdString(LevelName);
        SP_LOG("Unloading: ", level_name);

        if (!Std::containsKey(level_instances_, level_name)) {
            SP_LOG("WARNING: Unload unsuccessful: ", level_name);
            return;
        }

        ULevelStreamingDynamic* level_instance = Unreal::toPtr(level_instances_.at(level_name));
        SP_ASSERT(level_instance);
        level_instance->SetIsRequestingUnloadAndRemoval(true);
        Std::remove(level_instances_, level_name);
    }

    UFUNCTION(Exec)
    void SpOpenLevel(const FString& LevelName) const
    {
        // We use createFName(...) because UE converts LevelName back to a string and uses it as a travel URL (e.g., a
        // map that hasn't been loaded or a server address), so LevelName might not be a registered name.
        UGameplayStatics::OpenLevel(GetWorld(), Unreal::createFName(LevelName));
    }

    UFUNCTION(Exec)
    void SpToggleDebugCamera()
    {
        SP_ASSERT(GetWorld());

        APlayerController* player_controller = GetWorld()->GetFirstPlayerController();
        SP_ASSERT(player_controller);
        ASpDebugCameraController* sp_debug_camera_controller = Unreal::toPtr(sp_debug_camera_controller_);
        SP_ASSERT(sp_debug_camera_controller);

        // currently enabled so disable
        if (sp_debug_camera_controller->OriginalPlayer && sp_debug_camera_controller->OriginalControllerRef) {
            SP_ASSERT(!player_controller->Player);
            sp_debug_camera_controller->OriginalPlayer->SwitchController(sp_debug_camera_controller->OriginalControllerRef);
            sp_debug_camera_controller->OnDeactivate(sp_debug_camera_controller->OriginalControllerRef);
            SP_ASSERT(player_controller->Player);

        // currently disabled (and the default debug camera is disabled) so enable
        } else if (player_controller->Player) {
            sp_debug_camera_controller->OnActivate(player_controller);
            player_controller->Player->SwitchController(sp_debug_camera_controller);
            SP_ASSERT(!player_controller->Player);
        }
    }

    std::map<std::string, TWeakObjectPtr<ULevelStreamingDynamic>> level_instances_;
    TWeakObjectPtr<ASpDebugCameraController> sp_debug_camera_controller_;
};
