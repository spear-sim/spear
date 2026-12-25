//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <filesystem>
#include <string>

#include <BodySetupEnums.h>                // ECollisionTraceFlag
#include <ChaosSolverConfiguration.h>
#include <Containers/Array.h>
#include <Containers/EnumAsByte.h>
#include <Containers/UnrealString.h>       // FString
#include <Engine/EngineBaseTypes.h>        // ETickingGroup
#include <Engine/EngineTypes.h>            // EEndPlayReason, FRigidBodyErrorCorrection
#include <Engine/World.h>
#include <GameFramework/Actor.h>
#include <GameFramework/WorldSettings.h>   // FBroadphaseSettings
#include <HAL/Platform.h>                  // int32, SPCORE_API
#include <Kismet/GameplayStatics.h>
#include <Math/UnrealMathUtility.h>        // UE_SMALL_NUMBER
#include <Misc/App.h>
#include <PhysicsEngine/PhysicsSettings.h> // ESettingsDOF, ESettingsLockedAxis, FChaosPhysicsSettings, FPhysicalSurfaceName, FPhysicsPredictionSettings
#include <PhysicsSettingsEnums.h>          // EFrictionCombineMode
#include <UObject/ObjectMacros.h>          // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY, USTRUCT

#include "SpCore/Assert.h"
#include "SpCore/Config.h"
#include "SpCore/Log.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

#include "SpInitializeWorldManager.generated.h"

// This struct is intended to mimic UPhysicsSettings, but implemented as a USTRUCT so it can be declared
// directly as a member variable (not a pointer) in ASpInitializeWorldManager.

USTRUCT(BlueprintType)
struct FSpPhysicsSettings
{
    GENERATED_BODY()

private:

    //
    // Copied from Engine/Source/Runtime/Engine/Classes/PhysicsEngine/PhysicsSettings.h
    //

    // Settings for Networked Physics Prediction, experimental.
    UPROPERTY(EditAnywhere, Category=Replication, meta=(DisplayName="Physics Prediction (Experimental)"))
    FPhysicsPredictionSettings PhysicsPrediction;

    // Error correction data for replicating simulated physics (rigid bodies)
    UPROPERTY(EditAnywhere, Category=Replication)
    FRigidBodyErrorCorrection PhysicErrorCorrection;

    UPROPERTY()
    TEnumAsByte<ESettingsLockedAxis::Type> LockedAxis_DEPRECATED = ESettingsLockedAxis::None;

    // Useful for constraining all objects in the world, for example if you are making a 2D game using 3D environments.
    UPROPERTY(EditAnywhere, Category=Simulation)
    TEnumAsByte<ESettingsDOF::Type> DefaultDegreesOfFreedom = ESettingsDOF::Full3D;

    // If true, the internal physx face to UE face mapping will not be generated. This is a memory optimization available if you do not rely on face indices returned by scene queries.
    UPROPERTY(EditAnywhere, Category=Optimization)
    bool bSuppressFaceRemapTable = false;

    // If true, store extra information to allow FindCollisionUV to derive UV info from a line trace hit result, using the FindCollisionUV utility
    UPROPERTY(EditAnywhere, Category=Optimization, meta=(DisplayName="Support UV From Hit Results", ConfigRestartRequired=true))
    bool bSupportUVFromHitResults = false; // no initialization guidance but matches the UPhysicsSettings default object with default project settings

    // If true, physx will not update unreal with any bodies that have moved during the simulation. This should only be used if you have no physx simulation or you are manually updating the unreal data via polling physx.
    UPROPERTY(EditAnywhere, Category=Optimization)
    bool bDisableActiveActors = false;

    // Whether to disable generating KS pairs, enabling this makes switching between dynamic and static slower for actors - but speeds up contact generation by early rejecting these pairs
    UPROPERTY(EditAnywhere, Category=Optimization)
    bool bDisableKinematicStaticPairs = false; // no initialization guidance but matches the UPhysicsSettings default object with default project settings

    // Whether to disable generating KK pairs, enabling this speeds up contact generation, however it is required when using APEX destruction.
    UPROPERTY(EditAnywhere, Category=Optimization)
    bool bDisableKinematicKinematicPairs = false; // no initialization guidance but matches the UPhysicsSettings default object with default project settings

    // If true CCD will be ignored. This is an optimization when CCD is never used which removes the need for physx to check it internally.
    UPROPERTY(EditAnywhere, Category=Simulation)
    bool bDisableCCD = false; // no initialization guidance but matches the UPhysicsSettings default object with default project settings

    // Min Delta Time below which anim dynamics and rigidbody nodes will not simulate.
    UPROPERTY(EditAnywhere, Category=Framerate, meta=(ClampMin="0.0", UIMin="0.0", ClampMax="1.0", UIMax="1.0"))
    float AnimPhysicsMinDeltaTime = 0.0f;

    // Whether to simulate anim physics nodes in the tick where they're reset.
    UPROPERTY(EditAnywhere, Category=Simulation)
    bool bSimulateAnimPhysicsAfterReset = false;

    // Min Physics Delta Time; the simulation will not step if the delta time is below this value
    UPROPERTY(EditAnywhere, Category=Framerate, meta=(ClampMin="0.0", UIMin="0.0", ClampMax="0.0001", UIMax="0.0001"))
    float MinPhysicsDeltaTime = UE_SMALL_NUMBER;

    // Max Physics Delta Time to be clamped.
    UPROPERTY(EditAnywhere, Category=Framerate, meta=(ClampMin="0.0013", UIMin="0.0013", ClampMax="1.0", UIMax="1.0"))
    float MaxPhysicsDeltaTime = 1.0f / 30.0f;

    // Whether to substep the physics simulation. This feature is still experimental. Certain functionality might not work correctly
    UPROPERTY(EditAnywhere, Category=Framerate)
    bool bSubstepping = false; // no initialization guidance but matches the UPhysicsSettings default object with default project settings

    // Whether to substep the async physics simulation. This feature is still experimental. Certain functionality might not work correctly
    UPROPERTY(EditAnywhere, Category=Framerate)
    bool bSubsteppingAsync = false;

    // Whether to tick physics simulation on an async thread. This feature is still experimental. Certain functionality might not work correctly
    UPROPERTY(EditAnywhere, Category=Framerate)
    bool bTickPhysicsAsync = false;

    // If using async, the time step size to tick at. This feature is still experimental. Certain functionality might not work correctly
    UPROPERTY(EditAnywhere, Category=Framerate, meta=(EditCondition="bTickPhysicsAsync"))
    float AsyncFixedTimeStepSize = 1.0f / 30.0f;

    // Max delta time (in seconds) for an individual simulation substep.
    UPROPERTY(EditAnywhere, Category=Framerate, meta=(ClampMin="0.0013", UIMin="0.0013", ClampMax="1.0", UIMax="1.0", EditCondition="bSubStepping"))
    float MaxSubstepDeltaTime = 1.0f / 60.f;

    // Max number of substeps for physics simulation.
    UPROPERTY(EditAnywhere, Category=Framerate, meta=(ClampMin="1", UIMin="1", ClampMax="16", UIMax="16", EditCondition="bSubstepping"))
    int32 MaxSubsteps = 6;

    // Physics delta time smoothing factor for sync scene.
    UPROPERTY(EditAnywhere, Category=Framerate, AdvancedDisplay, meta=(ClampMin="0.0", UIMin="0.0", ClampMax="1.0", UIMax="1.0"))
    float SyncSceneSmoothingFactor = 0.0f;

    // Physics delta time initial average.
    UPROPERTY(EditAnywhere, Category=Framerate, AdvancedDisplay, meta=(ClampMin="0.0013", UIMin="0.0013", ClampMax="1.0", UIMax="1.0"))
    float InitialAverageFrameRate = 1.0f / 60.0f;

    // The number of frames it takes to rebuild the PhysX scene query AABB tree. The bigger the number, the smaller fetchResults takes per frame, but the more the tree deteriorates until a new tree is built
    UPROPERTY(EditAnywhere, Category=Framerate, AdvancedDisplay, meta=(ClampMin="4", UIMin="4"))
    int PhysXTreeRebuildRate = 10;

    // PhysicalMaterial Surface Types
    UPROPERTY(EditAnywhere, Category=PhysicalSurfaces)
    TArray<FPhysicalSurfaceName> PhysicalSurfaces;

    // If we want to Enable MPB or not globally. This is then overridden by project settings if not enabled.
    UPROPERTY(EditAnywhere, Category=Broadphase)
    FBroadphaseSettings DefaultBroadphaseSettings;

    // Minimum velocity delta required on a collinding object for Chaos to send a hit event
    UPROPERTY(EditAnywhere, Category=ChaosPhysics)
    float MinDeltaVelocityForHitEvents = 0.0f;

    // Chaos physics engine settings
    UPROPERTY(EditAnywhere, Category=ChaosPhysics)
    FChaosPhysicsSettings ChaosSettings;

    //
    // Copied from Engine/Source/Runtime/PhysicsCore/Public/PhysicsSettingsCore.h
    //

    // Default gravity.
    UPROPERTY(EditAnywhere, Category=Constants)
    float DefaultGravityZ = -980.0f;

    // Default terminal velocity for Physics Volumes.
    UPROPERTY(EditAnywhere, Category=Constants)
    float DefaultTerminalVelocity = 4000.0;

    // Default fluid friction for Physics Volumes.
    UPROPERTY(EditAnywhere, Category=Constants)
    float DefaultFluidFriction = 0.3f;

    // Amount of memory to reserve for PhysX simulate(), this is per pxscene and will be rounded up to the next 16K boundary
    UPROPERTY(EditAnywhere, Category=Constants, meta=(ClampMin="0", UIMin="0"))
    int32 SimulateScratchMemorySize = 262144;

    // Threshold for ragdoll bodies above which they will be added to an aggregate before being added to the scene
    UPROPERTY(EditAnywhere, Category=Constants, meta=(ClampMin="1", UIMin="1", ClampMax="127", UIMax="127"))
    int32 RagdollAggregateThreshold = 4;

    // Triangles from triangle meshes (BSP) with an area less than or equal to this value will be removed from physics collision data. Set to less than 0 to disable.
    UPROPERTY(EditAnywhere, Category=Constants, AdvancedDisplay, meta=(ClampMin = "-1.0", UIMin = "-1.0", ClampMax = "10.0", UIMax = "10.0"))
    float TriangleMeshTriangleMinAreaThreshold = 5.0f;

    // If set to true, the scene will use enhanced determinism at the cost of a bit more resources. See eENABLE_ENHANCED_DETERMINISM to learn about the specifics
    UPROPERTY(EditAnywhere, Category=Simulation)
    bool bEnableEnhancedDeterminism = false;

    // Enables shape sharing between sync and async scene for static rigid actors
    UPROPERTY(EditAnywhere, Category=Simulation, AdvancedDisplay)
    bool bEnableShapeSharing = false;

    // Enables persistent contact manifolds. This will generate fewer contact points, but with more accuracy. Reduces stability of stacking, but can help energy conservation.
    UPROPERTY(EditAnywhere, Category=Simulation, AdvancedDisplay)
    bool bEnablePCM = true;

    // Enables stabilization of contacts for slow moving bodies. This will help improve the stability of stacking.
    UPROPERTY(EditAnywhere, Category=Simulation, AdvancedDisplay)
    bool bEnableStabilization = false;

    // Whether to warn when physics locks are used incorrectly. Turning this off is not recommended and should only be used by very advanced users.
    UPROPERTY(EditAnywhere, Category=Simulation, AdvancedDisplay)
    bool bWarnMissingLocks = true;

    // Can 2D physics be used (Box2D)?
    UPROPERTY(EditAnywhere, Category=Simulation)
    bool bEnable2DPhysics = false;

    // If true, static meshes will use per poly collision as complex collision by default. If false the default behavior is the same as UseSimpleAsComplex.
    UPROPERTY(config)
    bool bDefaultHasComplexCollision_DEPRECATED = true;
    
    // Minimum relative velocity required for an object to bounce. A typical value for simulation stability is about 0.2 * gravity
    UPROPERTY(EditAnywhere, Category=Simulation, meta=(ClampMin="0", UIMin="0"))
    float BounceThresholdVelocity = 200.0f;

    // Friction combine mode, controls how friction is computed for multiple materials.
    UPROPERTY(EditAnywhere, Category=Simulation)
    TEnumAsByte<EFrictionCombineMode::Type> FrictionCombineMode = EFrictionCombineMode::Type::Average; // no initialization guidance but matches the UPhysicsSettings default object with default project settings

    // Restitution combine mode, controls how restitution is computed for multiple materials.
    UPROPERTY(EditAnywhere, Category=Simulation)
    TEnumAsByte<EFrictionCombineMode::Type> RestitutionCombineMode = EFrictionCombineMode::Type::Average; // no initialization guidance but matches the UPhysicsSettings default object with default project settings

    // Max angular velocity that a simulated object can achieve.
    UPROPERTY(EditAnywhere, Category=Simulation)
    float MaxAngularVelocity = 3600.0f; // 10 revolutions per second

    // Max velocity which may be used to depenetrate simulated physics objects. 0 means no maximum.
    UPROPERTY(EditAnywhere, Category=Simulation)
    float MaxDepenetrationVelocity = 0.0f; // no initialization guidance but matches the UPhysicsSettings default object with default project settings

    // Contact offset multiplier. When creating a physics shape we look at its bounding volume and multiply its minimum value by this multiplier. A bigger number will generate contact points earlier which results in higher stability at the cost of performance.
    UPROPERTY(EditAnywhere, Category=Simulation, meta=(ClampMin="0.001", UIMin="0.001"))
    float ContactOffsetMultiplier = 0.02f;

    // Min Contact offset.
    UPROPERTY(EditAnywhere, Category=Simulation, meta=(ClampMin="0.0001", UIMin="0.0001"))
    float MinContactOffset = 2.0f;

    // Max Contact offset.
    UPROPERTY(EditAnywhere, Category=Simulation, meta=(ClampMin="0.001", UIMin="0.001"))
    float MaxContactOffset = 8.0f;

    // If true, simulate physics for this component on a dedicated server. This should be set if simulating physics and replicating with a dedicated server.
    UPROPERTY(EditAnywhere, Category=Simulation)
    bool bSimulateSkeletalMeshOnDedicatedServer = true;

    // Determines the default physics shape complexity.
    UPROPERTY(EditAnywhere, Category=Simulation)
    TEnumAsByte<ECollisionTraceFlag> DefaultShapeComplexity = CTF_UseSimpleAndComplex; // no initialization guidance but matches the UPhysicsSettings default object with default project settings

    // Options to apply to Chaos solvers on creation
    UPROPERTY(EditAnywhere, Category=ChaosPhysics)
    FChaosSolverConfiguration SolverOptions;

    //
    // No public properties to copy from UDeveloperSettings in Engine/Source/Runtime/DeveloperSettings/Public/Engine/DeveloperSettings.h
    //
};

UCLASS(ClassGroup="SPEAR", HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class SPCORE_API ASpInitializeWorldManager : public AActor
{
    GENERATED_BODY()
public:
    ASpInitializeWorldManager()
    {
        SP_LOG_CURRENT_FUNCTION();

        PrimaryActorTick.bCanEverTick = true;
        PrimaryActorTick.bTickEvenWhenPaused = true; // we want to update bIsGamePaused when paused
        PrimaryActorTick.TickGroup = ETickingGroup::TG_PrePhysics;
    }

    ~ASpInitializeWorldManager() override
    {
        SP_LOG_CURRENT_FUNCTION();
    }

    // AActor interface
    void BeginPlay() override
    {
        SP_LOG_CURRENT_FUNCTION();

        AActor::BeginPlay();

        //
        // Initialize config system
        //

        if (bInitializeConfigSystem) {
            std::string config_file = Unreal::toStdString(ConfigFile);
            if (!Config::isInitialized() && std::filesystem::exists(config_file)) {
                SP_LOG("    Initializing config system...");
                Config::initialize(config_file);
                initialized_config_system_ = true;
            }
        }

        //
        // Override game paused
        //

        if (bOverrideGamePaused) {
            SP_LOG("    Overriding game paused...");
            SP_LOG("    Old game paused: ", UGameplayStatics::IsGamePaused(GetWorld()));
            SP_LOG("    New game paused: ", GamePaused);
            UGameplayStatics::SetGamePaused(GetWorld(), GamePaused);
        }

        //
        // Override benchmarking
        //

        if (bOverrideBenchmarking) {
            SP_LOG("    Overriding benchmarking...");
            SP_LOG("    Old benchmarking: ", FApp::IsBenchmarking());
            SP_LOG("    New benchmarking: ", Benchmarking);
            saved_benchmarking_ = FApp::IsBenchmarking();
            FApp::SetBenchmarking(Benchmarking);
        }

        //
        // Override fixed delta time
        //

        if (bOverrideFixedDeltaTime) {
            SP_LOG("    Overriding fixed delta time...");
            SP_LOG("    Old fixed delta time: ", FApp::GetFixedDeltaTime());
            SP_LOG("    New fixed delta time: ", FixedDeltaTime);
            saved_fixed_delta_time_ = FApp::GetFixedDeltaTime();
            FApp::SetFixedDeltaTime(FixedDeltaTime);
        }

        //
        // Override physics settings
        //

        if (bOverridePhysicsSettings) {
            std::string physics_settings_str = UnrealUtils::getObjectPropertiesAsString(&PhysicsSettings, FSpPhysicsSettings::StaticStruct());
            saved_physics_settings_str_ = UnrealUtils::getObjectPropertiesAsString(UPhysicsSettings::Get());

            SP_LOG("    Overriding physics settings...");
            SP_LOG("    Old physics settings: ");
            SP_LOG_NO_PREFIX(saved_physics_settings_str_);
            SP_LOG("    New physics settings: ");
            SP_LOG_NO_PREFIX(physics_settings_str);

            UnrealUtils::setObjectPropertiesFromString(UPhysicsSettings::Get(), physics_settings_str);
        }

        //
        // Validate physics settings
        //

        UPhysicsSettings* physics_settings = UPhysicsSettings::Get();
        if (FApp::IsBenchmarking() && physics_settings->bSubstepping) {
            double max_fixed_delta_time = physics_settings->MaxSubstepDeltaTime*physics_settings->MaxSubsteps;

            SP_LOG("    Validating physics settings...");
            SP_LOG("    Current fixed delta time:         ", FApp::GetFixedDeltaTime());
            SP_LOG("    Maximum allowed fixed delta time: ", max_fixed_delta_time);

            SP_ASSERT(FApp::GetFixedDeltaTime() <= max_fixed_delta_time);
        }
    }

    void EndPlay(const EEndPlayReason::Type end_play_reason) override
    {
        SP_LOG_CURRENT_FUNCTION();

        // FApp and UPhysicsSettings are global, so we restore them here to avoid leaking our overrides into the editor
        // after a play-in-editor session ends. We don't need to restore the game paused state because it is per-world.

        if (bOverridePhysicsSettings) {
            SP_LOG("    Restoring physics settings...");
            UnrealUtils::setObjectPropertiesFromString(UPhysicsSettings::Get(), saved_physics_settings_str_);
            saved_physics_settings_str_.clear();
        }

        if (bOverrideFixedDeltaTime) {
            SP_LOG("    Restoring fixed delta time: ", saved_fixed_delta_time_);
            FApp::SetFixedDeltaTime(saved_fixed_delta_time_);
            saved_fixed_delta_time_ = 0.0;
        }

        if (bOverrideBenchmarking) {
            SP_LOG("    Restoring benchmarking: ", saved_benchmarking_);
            FApp::SetBenchmarking(saved_benchmarking_);
            saved_benchmarking_ = false;
        }

        if (initialized_config_system_) {
            SP_LOG("    Terminating config system...");
            initialized_config_system_ = false;
            Config::terminate();
        }

        AActor::EndPlay(end_play_reason);
    }

    void Tick(float delta_time) override
    {
        AActor::Tick(delta_time);

        bIsGamePaused = UGameplayStatics::IsGamePaused(GetWorld());
    }

    // Initialize config system

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool bInitializeConfigSystem = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    FString ConfigFile;

    // Override game paused. If bOverrideGamePaused is true, WorldRegistryService doesn't override the game paused
    // state, so our override takes precedence over SP_SERVICES.WORLD_REGISTRY_SERVICE.OVERRIDE_GAME_PAUSED.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool bOverrideGamePaused = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool GamePaused = false;

    // Calling UGameplayStatics::SetGamePaused(...) doesn't synchronize with the editor's play/pause button, so we
    // provide a custom button and a read-only property to update and visualize the engine-level (as opposed to the
    // editor-level) game paused state. Both interact directly with UGameplayStatics, so they are guaranteed to be
    // synchronized with the engine-level state.

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void ToggleGamePaused()
    {
        UWorld* world = GetWorld();
        UGameplayStatics::SetGamePaused(world, !UGameplayStatics::IsGamePaused(world));
    }

    // Override benchmarking
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool bOverrideBenchmarking = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool Benchmarking = false;

    // Override fixed delta time
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    bool bOverrideFixedDeltaTime = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    double FixedDeltaTime = 1.0/30.0; // Engine/Source/Runtime/Core/Private/Misc/App.cpp

    // Override physics settings. Note that FSpPhysicsSettings isn't compatible with BlueprintReadWrite so we
    // can't edit using the built-in editor-only Python API.

    UPROPERTY(EditAnywhere, Category="SPEAR")
    bool bOverridePhysicsSettings = false;
    UPROPERTY(EditAnywhere, Category="SPEAR")
    FSpPhysicsSettings PhysicsSettings;

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    bool bIsGamePaused = false;

private:
    bool initialized_config_system_ = false;

    // Values saved in BeginPlay() so they can be restored in EndPlay().
    bool saved_benchmarking_ = false;
    double saved_fixed_delta_time_ = 0.0;
    std::string saved_physics_settings_str_;
};
