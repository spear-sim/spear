//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // uint8_t, uint64_t

#include <map>
#include <memory>  // std::make_unique, std::unique_ptr
#include <ranges>  // std::views::all, std::views::transform
#include <string>  // std::to_string
#include <utility> // std::move, std::pair
#include <vector>

#include <Components/ActorComponent.h>
#include <Components/StaticMeshComponent.h>
#include <Containers/Array.h>
#include <Containers/Map.h>
#include <Containers/Set.h>
#include <Containers/UnrealString.h>     // FString
#include <Delegates/IDelegateInstance.h> // FDelegateHandle
#include <Engine/EngineTypes.h>          // EEndPlayReason
#include <Engine/StaticMeshActor.h>
#include <Engine/World.h>                // FActorSpawnParameters
#include <GameFramework/Actor.h>
#include <HAL/Platform.h>                // uint8
#include <Math/Rotator.h>
#include <Math/Vector.h>
#include <PhysicsEngine/BodyInstance.h>
#include <UObject/Class.h>               // UClass, UScriptStruct
#include <UObject/Object.h>              // UObject
#include <UObject/ObjectMacros.h>        // EPropertyFlags, GENERATED_BODY, UCLASS, UENUM, UFUNCTION, UPROPERTY
#include <UObject/ObjectPtr.h>           // TObjectPtr
#include <UObject/Script.h>              // EFunctionFlags
#include <UObject/UnrealType.h>          // FProperty

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/SharedMemory.h"
#include "SpCore/SpArray.h"
#include "SpCore/SpFuncComponent.h"
#include "SpCore/SpSceneCaptureComponent2D.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealObj.h"
#include "SpCore/UnrealUtils.h"

#include "SpUnrealTypes/SpActorHitManager.h"

#include "SpDebugManager.generated.h"

UENUM(BlueprintType)
enum class ESpDebugManagerEnum : uint8
{
    Hello,
    World
};

UCLASS(ClassGroup="SPEAR", Config=Spear, HideCategories=(Actor, Collision, Cooking, DataLayers, HLOD, Input, LevelInstance, Navigation, Networking, Physics, Rendering, Replication, WorldPartition))
class ASpDebugManager : public AActor
{
    GENERATED_BODY()
public:
    // CALLED for the CDO
    // CALLED for a newly added editor-world object, when adding the object to a map
    // CALLED for an existing editor-world object, when loading the map
    // CALLED for an existing PIE-world object, when pressing play (SpFuncComponent is set to nullptr initially, and then is set to a new USpFuncComponent* not owned by any other actor)
    ASpDebugManager()
    {
        SP_LOG_CURRENT_FUNCTION();

        SpFuncComponent = UnrealUtils::createSceneComponentInsideOwnerConstructor<USpFuncComponent>(this, "sp_func_component");
        SP_ASSERT(SpFuncComponent);
    }

    // CALLED for the CDO
    // CALLED for a newly removed editor-world object, when removing the object from the map (but only called when the map is unloaded, and at this point, SpFuncComponent is nullptr)
    // CALLED for an existing editor-world object, when unloading the map (at this point, SpFuncComponent points to the USpFuncComponent* from the constructor)
    // CALLED for an existing PIE-world object, when pressing stop
    ~ASpDebugManager() override
    {
        SP_LOG_CURRENT_FUNCTION();
    }

    // AActor interface
    // CALLED for the CDO
    // CALLED for a newly added editor-world object, when adding the object to a map
    // CALLED for an existing editor-world object, when loading the map
    // CALLED for an existing PIE-world object, when pressing play (at this point, SpFuncComponent points to the new USpFuncComponent* from the constructor)
    void PostInitProperties() override
    {
        SP_LOG_CURRENT_FUNCTION();

        AActor::PostInitProperties();
    }

    // NOT CALLED for the CDO
    // CALLED for a newly added editor-world object, when adding the object to a map
    // NOT CALLED for an existing editor-world object, when loading the map
    // NOT CALLED for an existing PIE-world object, when pressing play
    void PostActorCreated() override
    {
        SP_LOG_CURRENT_FUNCTION();

        AActor::PostActorCreated();
    }

    // NOT CALLED for the CDO
    // NOT CALLED for a newly added editor-world object, when adding the object to a map
    // CALLED for an existing editor-world object, when loading the map
    // CALLED for an existing PIE-world object, when pressing play (at this point, SpFuncComponent points to the new USpFuncComponent* from the constructor)
    void PostLoad() override
    {
        SP_LOG_CURRENT_FUNCTION();

        AActor::PostLoad();
    }

    // NOT CALLED for the CDO
    // NOT CALLED for a newly added editor-world object, when adding the object to a map
    // NOT CALLED for an existing editor-world object, when loading the map
    // CALLED for an existing PIE-world object, when pressing play (at this point, SpFuncComponent points to the new USpFuncComponent* from the constructor)
    void BeginPlay() override
    {
        SP_LOG_CURRENT_FUNCTION();

        AActor::BeginPlay();
    }

    // NOT CALLED for the CDO
    // NOT CALLED for a newly added editor-world object, when adding the object to a map
    // NOT CALLED for an existing editor-world object, when loading the map
    // CALLED for an existing PIE-world object, when pressing stop (at this point, SpFuncComponent points to the new USpFuncComponent* from the constructor)
    void EndPlay(const EEndPlayReason::Type end_play_reason) override
    {
        SP_LOG_CURRENT_FUNCTION();

        AActor::EndPlay(end_play_reason);
    }

    // CALLED for the CDO
    // CALLED for a newly removed editor-world object, when removing the object from the map (but only called when the map is unloaded, and at this point, SpFuncComponent is nullptr)
    // CALLED for an existing editor-world object, when unloading the map (at this point, SpFuncComponent points to the USpFuncComponent* from the constructor)
    // CALLED for an existing PIE-world object, when pressing stop (at this point, SpFuncComponent points to the new USpFuncComponent* from the constructor)
    void BeginDestroy() override
    {
        SP_LOG_CURRENT_FUNCTION();

        AActor::BeginDestroy();
    }

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Config, Category="SPEAR", DisplayName="My debug string")
    FString DebugString;

private:
    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void Initialize() // can't be const
    {
        SP_LOG_CURRENT_FUNCTION();

        if (!shared_memory_region_) {
            SP_ASSERT(SpFuncComponent);

            uint64_t shared_memory_num_bytes = 1024;
            shared_memory_region_ = std::make_unique<SharedMemoryRegion>(shared_memory_num_bytes);
            SP_ASSERT(shared_memory_region_);

            // The name chosen here for our shared memory region does not need to be globally unique. It only needs
            // to be unique within this SpFuncComponent.
            shared_memory_view_ = SpArraySharedMemoryView(shared_memory_region_->getView(), "smem:sp_debug_manager", SpArraySharedMemoryUsageFlags::ReturnValue);
            SpFuncComponent->registerSharedMemoryView(shared_memory_view_);

            SpFuncComponent->registerFunc("hello_world", [this](SpFuncDataBundle& args) -> SpFuncDataBundle {

                // define arg objects
                SpArrayView<double> action("action");
                SpArrayView<double> action_shared("action_shared");
                UnrealObj<FVector> in_location("in_location");
                UnrealObj<FRotator> in_rotation("in_rotation");

                // initialize arg objects from the data bundle that was passed in
                SpArrayUtils::setViews({action.getPtr(), action_shared.getPtr()}, args.packed_arrays_);
                UnrealObjUtils::setObjectPropertiesFromStrings({in_location.getPtr(), in_rotation.getPtr()}, args.unreal_obj_strings_);

                std::span<const double> action_view        = action.getView();
                std::span<const double> action_shared_view = action_shared.getView();

                SP_LOG("    action[0]:        ", Std::at(action_view, 0));
                SP_LOG("    action[1]:        ", Std::at(action_view, 1));
                SP_LOG("    action[2]:        ", Std::at(action_view, 2));
                SP_LOG("    action_shared[0]: ", Std::at(action_shared_view, 0));
                SP_LOG("    action_shared[1]: ", Std::at(action_shared_view, 1));
                SP_LOG("    action_shared[2]: ", Std::at(action_shared_view, 2));
                SP_LOG("    in_location:      ", in_location.getObj().X, " ", in_location.getObj().Y, " ", in_location.getObj().Z);
                SP_LOG("    in_rotation:      ", in_rotation.getObj().Pitch, " ", in_rotation.getObj().Yaw, " ", in_rotation.getObj().Roll);
                SP_LOG("    info:             ", args.info_);

                // define return value objects
                SpArray<double> observation("observation");
                SpArray<double> observation_shared("observation_shared");
                UnrealObj<FVector> out_location("out_location");
                UnrealObj<FRotator> out_rotation("out_rotation");

                // set return value objects
                observation.setDataSource({12.0, 13.0, 14.0});
                observation_shared.setDataSource(shared_memory_view_, {3});
                observation_shared.setDataValues({15.0, 16.0, 17.0});
                out_location.setObj(FVector(18.0, 19.0, 20.0));
                out_rotation.setObj(FRotator(21.0, 22.0, 23.0));
                std::string info = "Success";

                std::span<double> observation_view        = observation.getView();
                std::span<double> observation_shared_view = observation_shared.getView();

                SP_LOG("    observation[0]:        ", Std::at(observation_view, 0));
                SP_LOG("    observation[1]:        ", Std::at(observation_view, 1));
                SP_LOG("    observation[2]:        ", Std::at(observation_view, 2));
                SP_LOG("    observation_shared[0]: ", Std::at(observation_shared_view, 0));
                SP_LOG("    observation_shared[1]: ", Std::at(observation_shared_view, 1));
                SP_LOG("    observation_shared[2]: ", Std::at(observation_shared_view, 2));
                SP_LOG("    out_location:          ", out_location.getObj().X, " ", out_location.getObj().Y, " ", out_location.getObj().Z);
                SP_LOG("    out_rotation:          ", out_rotation.getObj().Pitch, " ", out_rotation.getObj().Yaw, " ", out_rotation.getObj().Roll);
                SP_LOG("    info:                  ", info);

                // initialize output data bundle from return value objects
                SpFuncDataBundle return_values;
                return_values.packed_arrays_ = SpArrayUtils::moveToPackedArrays({observation.getPtr(), observation_shared.getPtr()});
                return_values.unreal_obj_strings_ = UnrealObjUtils::getObjectPropertiesAsStrings({out_location.getPtr(), out_rotation.getPtr()});
                return_values.info_ = info;

                return return_values;
            });
        }
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void Terminate() // can't be const
    {
        SP_LOG_CURRENT_FUNCTION();

        if (shared_memory_region_) {
            SpFuncComponent->unregisterFunc("hello_world");
            SpFuncComponent->unregisterSharedMemoryView(shared_memory_view_);

            shared_memory_region_ = nullptr;
        }
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void LoadConfig() // can't be const
    {
        SP_LOG_CURRENT_FUNCTION();

        AActor::LoadConfig();
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void SaveConfig() // can't be const
    {
        SP_LOG_CURRENT_FUNCTION();

        AActor::SaveConfig();
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void PrintDebugString() const
    {
        SP_LOG_CURRENT_FUNCTION();
        SP_LOG("DebugString: ", Unreal::toStdString(DebugString));
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void GetAndSetObjectProperties() // can't be const
    {
        SP_LOG_CURRENT_FUNCTION();

        UWorld* world = GetWorld();
        SP_ASSERT(world);

        std::map<std::string, AStaticMeshActor*> static_mesh_actors = UnrealUtils::findActorsByNameAsMap<AStaticMeshActor>(world, "Debug/SM_Prop_04");
        SP_ASSERT(Std::containsKey(static_mesh_actors, "Debug/SM_Prop_04"));
        SP_ASSERT(static_mesh_actors.at("Debug/SM_Prop_04"));

        AStaticMeshActor* static_mesh_actor = UnrealUtils::findActorByName<AStaticMeshActor>(world, "Debug/SM_Prop_04");
        SP_ASSERT(static_mesh_actor);

        // Get actor from class
        std::vector<AActor*> static_mesh_actors_from_class = UnrealUtils::findActorsByClass(AStaticMeshActor::StaticClass(), world);
        SP_ASSERT(!static_mesh_actors_from_class.empty());
        AActor* static_mesh_actor_from_class = static_mesh_actors_from_class.at(0);
        SP_LOG(Unreal::getUnrealName(static_mesh_actor_from_class));

        // Get and set object properties from UObject*
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(static_mesh_actor));

        UnrealUtils::setObjectPropertiesFromString(static_mesh_actor, "{\"bHidden\": true}"); // partial updates are allowed
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(static_mesh_actor));

        UnrealUtils::setObjectPropertiesFromString(static_mesh_actor, "{\"bHidden\": false}");
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(static_mesh_actor));

        // Find properties by fully qualified name (pointers like RootComponent are handled correctly)
        SpPropertyDesc root_component_property_desc = UnrealUtils::resolveProperty(static_mesh_actor, "RootComponent");
        SpPropertyDesc relative_location_property_desc = UnrealUtils::resolveProperty(static_mesh_actor, "RootComponent.RelativeLocation");

        // Get property value from SpPropertyDesc
        SP_LOG(UnrealUtils::toStringFromPtr(static_mesh_actor->GetStaticMeshComponent()));
        SP_LOG(UnrealUtils::getPropertyValueAsString(root_component_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(relative_location_property_desc).value_);

        // Pointer properties can be set by converting the desired pointer value to a string
        UnrealUtils::setPropertyValueFromString(root_component_property_desc, UnrealUtils::toStringFromPtr(static_mesh_actor->GetStaticMeshComponent()));
        SP_LOG(UnrealUtils::getPropertyValueAsString(root_component_property_desc).value_);

        UStaticMeshComponent* static_mesh_component = UnrealUtils::getComponentByType<UStaticMeshComponent>(static_mesh_actor);
        SP_ASSERT(static_mesh_component);
        SP_LOG(static_mesh_component);

        // Get component from class
        UActorComponent* actor_component = UnrealUtils::getComponentByClass(USceneComponent::StaticClass(), static_mesh_actor);
        SP_ASSERT(actor_component);
        SP_LOG(actor_component);

        USceneComponent* scene_component = UnrealUtils::getChildComponentByClass(USceneComponent::StaticClass(), static_mesh_actor);
        SP_ASSERT(scene_component);
        SP_LOG(scene_component);

        SpPropertyDesc relative_location_property_desc_  = UnrealUtils::resolveProperty(static_mesh_component, "RelativeLocation");
        SpPropertyDesc relative_location_x_property_desc = UnrealUtils::resolveProperty(static_mesh_component, "RelativeLocation.X");
        SpPropertyDesc relative_location_y_property_desc = UnrealUtils::resolveProperty(static_mesh_component, "RelativeLocation.Y");
        SpPropertyDesc relative_location_z_property_desc = UnrealUtils::resolveProperty(static_mesh_component, "RelativeLocation.Z");
        SpPropertyDesc body_instance_property_desc       = UnrealUtils::resolveProperty(static_mesh_component, "BodyInstance");
        SpPropertyDesc com_nudge_property_desc           = UnrealUtils::resolveProperty(static_mesh_component, "BodyInstance.COMNudge");
        SpPropertyDesc com_nudge_x_property_desc         = UnrealUtils::resolveProperty(static_mesh_component, "BodyInstance.COMNudge.X");
        SpPropertyDesc com_nudge_y_property_desc         = UnrealUtils::resolveProperty(static_mesh_component, "BodyInstance.COMNudge.Y");
        SpPropertyDesc com_nudge_z_property_desc         = UnrealUtils::resolveProperty(static_mesh_component, "BodyInstance.COMNudge.Z");
        SpPropertyDesc com_nudge_property_desc_          = UnrealUtils::resolveProperty(static_mesh_component, "bodyinstance.comnudge"); // not case-sensitive
        SpPropertyDesc simulate_physics_property_desc    = UnrealUtils::resolveProperty(static_mesh_component, "BodyInstance.bSimulatePhysics");
        SpPropertyDesc component_velocity_property_desc  = UnrealUtils::resolveProperty(static_mesh_component, "ComponentVelocity"); // defined in base class

        // Get property value from SpPropertyDesc
        SP_LOG(UnrealUtils::getPropertyValueAsString(relative_location_property_desc_).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(relative_location_x_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(relative_location_y_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(relative_location_z_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(body_instance_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(com_nudge_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(com_nudge_x_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(com_nudge_y_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(com_nudge_z_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(com_nudge_property_desc_).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(simulate_physics_property_desc).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(component_velocity_property_desc).value_);

        void* value_ptr = nullptr;
        UStruct* ustruct = nullptr;

        // Get property values from void* and UStruct*
        value_ptr = &(static_mesh_component->BodyInstance);
        ustruct = FBodyInstance::StaticStruct(); // could also use Unreal::getStaticStruct<FBodyInstance>()
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(value_ptr, ustruct));
        SP_LOG();

        // Get property values from void* and UStruct*
        value_ptr = relative_location_property_desc.value_ptr_;
        ustruct = Unreal::getStaticStruct<FVector>();
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(value_ptr, ustruct));
        SP_LOG();

        static int i = 1;
        std::string str;
        FVector vec(1.23, 4.56, 7.89);

        // Set property value from void* and UStruct*
        str = Std::toString("{", "\"x\": ", 12.3*i, ", \"y\": ", 45.6*i, "}");
        value_ptr = &vec;
        ustruct = Unreal::getStaticStruct<FVector>();
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(value_ptr, ustruct));
        UnrealUtils::setObjectPropertiesFromString(value_ptr, ustruct, str);
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(value_ptr, ustruct));
        SP_LOG();

        // Set property value from SpPropertyDesc
        str = Std::toString("{", "\"x\": ", 1.1*i, ", \"y\": ", 2.2*i, ", \"z\": ", 3.3*i, "}");
        SP_LOG(UnrealUtils::getPropertyValueAsString(relative_location_property_desc).value_);
        UnrealUtils::setPropertyValueFromString(relative_location_property_desc, str);
        SP_LOG(UnrealUtils::getPropertyValueAsString(relative_location_property_desc).value_);
        SP_LOG();

        // Set property value from SpPropertyDesc
        str = "1.2345";
        SP_LOG(UnrealUtils::getPropertyValueAsString(relative_location_z_property_desc).value_);
        UnrealUtils::setPropertyValueFromString(relative_location_z_property_desc, str);
        SP_LOG(UnrealUtils::getPropertyValueAsString(relative_location_z_property_desc).value_);
        SP_LOG();

        // String properties can be get and set using our Unreal API
        MyString = Unreal::toFString("HELLO WORLD!");

        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "MyString")).value_);
        UnrealUtils::setPropertyValueFromString(UnrealUtils::resolveProperty(this, "MyString"), "hello world!");
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "MyString")).value_);

        SP_LOG(UnrealUtils::getObjectPropertiesAsString(this));

        // Arrays can be indexed when searching for properties
        ArrayOfInts.Add(10);
        ArrayOfInts.Add(20);
        ArrayOfInts.Add(30);
        ArrayOfVectors.Add(FVector(1.0, 2.0, 3.0));
        ArrayOfVectors.Add(FVector(4.0, 5.0, 6.0));
        ArrayOfStrings.Add(Unreal::toFString("Hello"));
        ArrayOfPointers.Add(this);
        ArrayOfPointers.Add(nullptr);
        ArrayOfPointers.Add(this);
        ArrayOfEnums.Add(ESpDebugManagerEnum::Hello);
        ArrayOfEnums.Add(ESpDebugManagerEnum::World);
        ArrayOfEnums.Add(ESpDebugManagerEnum::Hello);
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(this));

        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "ArrayOfInts[1]")).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "ArrayOfVectors[1]")).value_);

        UnrealUtils::setPropertyValueFromString(UnrealUtils::resolveProperty(this, "PrimaryActorTick.TickGroup"), "TG_PostPhysics");
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "PrimaryActorTick.TickGroup")).value_);
        UnrealUtils::setPropertyValueFromString(UnrealUtils::resolveProperty(this, "PrimaryActorTick.TickGroup"), "TG_PrePhysics");
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "PrimaryActorTick.TickGroup")).value_);

        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "ArrayOfInts")).value_);
        UnrealUtils::setPropertyValueFromString(UnrealUtils::resolveProperty(this, "ArrayOfInts"), "[9, 8, 7, 6, 5, 4, 3, 2, 1, 0]");
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "ArrayOfInts")).value_);

        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "ArrayOfVectors")).value_);
        str = Std::toString("{", "\"x\": ", 12.3*i, ", \"y\": ", 45.6*i, ", \"z\": ", 78.9*i, "}");
        UnrealUtils::setPropertyValueFromString(UnrealUtils::resolveProperty(this, "ArrayOfVectors"), "[ " + str + ", " + str + ", " + str + "]");
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "ArrayOfVectors")).value_);

        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "ArrayOfPointers")).value_);
        UnrealUtils::setPropertyValueFromString(UnrealUtils::resolveProperty(this, "ArrayOfPointers"), "[\"0x0\", \"" + UnrealUtils::toStringFromPtr(static_mesh_actor->GetStaticMeshComponent()) + "\"]");
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "ArrayOfPointers")).value_);

        MapFromIntToInt.Add(1, 2);
        MapFromIntToInt.Add(3, 4);
        MapFromIntToInt.Add(5, 6);
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(this));

        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "MapFromIntToInt")).value_);
        UnrealUtils::setPropertyValueFromString(UnrealUtils::resolveProperty(this, "MapFromIntToInt"), "{\"10\": 20, \"30\": 40, \"3\": 100}");
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "MapFromIntToInt")).value_);

        MapFromStringToVector.Add(Unreal::toFString("Hello"), 1.0*vec);
        MapFromStringToVector.Add(Unreal::toFString("World"), 2.0*vec);
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(this));

        // Maps can also be indexed when searching for properties
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "MapFromIntToInt")).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "MapFromStringToVector")).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "MapFromIntToInt[3]")).value_);
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "MapFromStringToVector[\"World\"]")).value_);

        SetOfStrings.Add("Hello");
        SetOfStrings.Add("1");
        SetOfStrings.Add("World");
        SetOfStrings.Add("2");
        SP_LOG(UnrealUtils::getObjectPropertiesAsString(this));
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "SetOfStrings")).value_);

        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "SetOfStrings")).value_);
        UnrealUtils::setPropertyValueFromString(UnrealUtils::resolveProperty(this, "SetOfStrings"), "[\"10\", \"Hello\", \"30\"]");
        SP_LOG(UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, "SetOfStrings")).value_);

        i++;
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void CallFunctions() // can't be const
    {
        SP_LOG_CURRENT_FUNCTION();

        static int i = 1;

        UWorld* world = GetWorld();
        SP_ASSERT(world);

        AStaticMeshActor* static_mesh_actor = UnrealUtils::findActorByName<AStaticMeshActor>(GetWorld(), "Debug/SM_Prop_04");
        SP_ASSERT(static_mesh_actor);

        UStaticMeshComponent* static_mesh_component = UnrealUtils::getComponentByType<UStaticMeshComponent>(static_mesh_actor);
        SP_ASSERT(static_mesh_component);

        FVector location;
        UFunction* ufunction = nullptr;
        std::map<std::string, std::string> args;
        std::map<std::string, SpPropertyValue> return_values;
        std::string vec_str = Std::toString("{", "\"x\": ", 1.1*i, ", \"y\": ", 2.2*i, ", \"z\": ", 3.3*i, "}");

        location = static_mesh_actor->K2_GetActorLocation();
        SP_LOG("location.X: ", location.X, ", location.Y: ", location.Y, ", location.Z: ", location.Z);

        location = static_mesh_actor->GetActorLocation();
        SP_LOG("location.X: ", location.X, ", location.Y: ", location.Y, ", location.Z: ", location.Z);

        ufunction = UnrealUtils::findFunctionByName(static_mesh_actor->GetClass(), "K2_GetActorLocation");
        return_values = UnrealUtils::callFunction(GetWorld(), static_mesh_actor, ufunction, {});
        SP_LOG("return_values.at(\"ReturnValue\").value_: ", return_values.at("ReturnValue").value_);
        SP_LOG("return_values.at(\"ReturnValue\").type_id_: ", return_values.at("ReturnValue").type_id_);

        args = {{"Arg0", "Hello World"}, {"Arg1", "true"}, {"Arg2", "12345"}, {"Arg3", vec_str}};
        ufunction = UnrealUtils::findFunctionByName(this->GetClass(), "GetString");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), this, ufunction, args);
        SP_LOG(return_values.at("ReturnValue").value_);

        args = {{"Arg0", "Hello World"}, {"Arg1", "true"}, {"Arg2", "12345"}, {"Arg3", vec_str}};
        ufunction = UnrealUtils::findFunctionByName(this->GetClass(), "GetVector");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), this, ufunction, args);
        SP_LOG(return_values.at("Arg3").value_); // Arg3 is modified by GetVector(...)
        SP_LOG(return_values.at("ReturnValue").value_);

        // Pointers can be passed into functions by converting them to strings, and static functions can be
        // called by passing in the class' default object when calling callFunction(...).
        args = {{"Arg0", "Hello World"}, {"Arg1", "true"}};
        ufunction = UnrealUtils::findFunctionByName(this->GetClass(), "GetWorldContextObject");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), this->GetClass()->GetDefaultObject(), ufunction, args);
        SP_LOG(return_values.at("ReturnValue").value_);

        args = {};
        ufunction = UnrealUtils::findFunctionByName(this->GetClass(), "UpdateData");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), this->GetClass()->GetDefaultObject(), ufunction, args);
        SP_LOG(return_values.at("InMapFromStringToVector").value_);
        SP_LOG(return_values.at("InArrayOfVectors").value_);

        //
        // Since partial updates are allowed throughout our setObjectPropertiesFromString(...) and
        // setPropertyValueFromString(...) interfaces, we follow the same convention in our callFunction(...)
        // interface. For each object that gets passed to a given target function, we attempt to initialize
        // it as follows. First, we set its entire memory region to 0, then we (partially) update it
        // according to its corresponding string in the args std::map provided by the caller. This approach
        // enables a caller to explicitly initialize a subset of data members when passing an object to a
        // target function, but always allows the caller to fully initialize the object if necessary. We also
        // allow entire arguments to be omitted from args, in which case the default-initialized (as
        // described above) object will be passed to the target function without further modification.
        //
        // The signature for the target function below is as follows,
        //
        //     void SceneComponent::K2_AddRelativeLocation(
        //         FVector DeltaLocation, bool bSweep, FHitResult& SweepHitResult, bool bTeleport);
        //
        // where SweepHitResult is an "out" parameter used to return additional data to the caller. Since
        // SweepHitResult will be filled in by the target function anyway, we simply omit it from args.
        // Regardless of whether or not it is included in args, SweepHitResult (and all other arguments) are
        // always included in the values returned by callFunction(...). So the caller can always access any
        // additional data that was filled in by the target function, as well as the target function's formal
        // return value.
        //

        args = {{"DeltaLocation", vec_str}, {"bSweep", "false"}, {"bTeleport", "false"}};
        ufunction = UnrealUtils::findFunctionByName(static_mesh_component->GetClass(), "K2_AddRelativeLocation");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), static_mesh_component, ufunction, args);
        SP_LOG(return_values.at("SweepHitResult").value_);

        i++;

        std::vector<ASpActorHitManager*> sp_actor_hit_managers = UnrealUtils::findActorsByName<ASpActorHitManager>(GetWorld(), "Debug/ActorHitManager");
        if (sp_actor_hit_managers.empty()) {
            SP_LOG("    Couldn't find Debug/ActorHitManager, giving up...");
            return;
        }
        ASpActorHitManager* sp_actor_hit_manager = sp_actor_hit_managers.at(0);
        SP_ASSERT(sp_actor_hit_manager);

        ufunction = UnrealUtils::findFunctionByName(sp_actor_hit_manager->GetClass(), "GetActorHitDescs");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), sp_actor_hit_manager, ufunction);
        SP_LOG(return_values.at("ReturnValue").value_);
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void CallSpFunc() const
    {
        SP_LOG_CURRENT_FUNCTION();

        if (shared_memory_region_) {
            USpFuncComponent* sp_func_component = UnrealUtils::getComponentByType<USpFuncComponent>(this);
            SP_ASSERT(sp_func_component);

            // define arg objects
            SpArray<double> action("action");
            SpArray<double> action_shared("action_shared");
            UnrealObj<FVector> in_location("in_location");
            UnrealObj<FRotator> in_rotation("in_rotation");

            // set arg objects
            action.setDataSource({0.0, 1.0, 2.0});
            action_shared.setDataSource(shared_memory_view_, {3});
            action_shared.setDataValues({3.0, 4.0, 5.0});
            in_location.setObj(FVector(6.0, 7.0, 8.0));
            in_rotation.setObj(FRotator(9.0, 10.0, 11.0));
            std::string info = "Hello world";

            std::span<double> action_view        = action.getView();
            std::span<double> action_shared_view = action_shared.getView();

            SP_LOG("    action[0]:        ", Std::at(action_view, 0));
            SP_LOG("    action[1]:        ", Std::at(action_view, 1));
            SP_LOG("    action[2]:        ", Std::at(action_view, 2));
            SP_LOG("    action_shared[0]: ", Std::at(action_shared_view, 0));
            SP_LOG("    action_shared[1]: ", Std::at(action_shared_view, 1));
            SP_LOG("    action_shared[2]: ", Std::at(action_shared_view, 2));
            SP_LOG("    in_location:      ", in_location.getObj().X, " ", in_location.getObj().Y, " ", in_location.getObj().Z);
            SP_LOG("    in_rotation:      ", in_rotation.getObj().Pitch, " ", in_rotation.getObj().Yaw, " ", in_rotation.getObj().Roll);
            SP_LOG("    info:             ", info);

            // initialize data bundle from arg objects
            SpFuncDataBundle args;
            args.packed_arrays_ = SpArrayUtils::moveToPackedArrays({action.getPtr(), action_shared.getPtr()});
            args.unreal_obj_strings_ = UnrealObjUtils::getObjectPropertiesAsStrings({in_location.getPtr(), in_rotation.getPtr()});
            args.info_ = info;

            // call function
            SpFuncDataBundle return_values = sp_func_component->callFunc("hello_world", args);

            // define return value objects
            SpArrayView<double> observation("observation");
            SpArrayView<double> observation_shared("observation_shared");
            UnrealObj<FVector> out_location("out_location");
            UnrealObj<FRotator> out_rotation("out_rotation");

            // initialize return value objects from data bundle
            SpArrayUtils::setViews({observation.getPtr(), observation_shared.getPtr()}, return_values.packed_arrays_);
            UnrealObjUtils::setObjectPropertiesFromStrings({out_location.getPtr(), out_rotation.getPtr()}, return_values.unreal_obj_strings_);

            std::span<const double> observation_view        = observation.getView();
            std::span<const double> observation_shared_view = observation_shared.getView();

            SP_LOG("    observation[0]:        ", Std::at(observation_view, 0));
            SP_LOG("    observation[1]:        ", Std::at(observation_view, 1));
            SP_LOG("    observation[2]:        ", Std::at(observation_view, 2));
            SP_LOG("    observation_shared[0]: ", Std::at(observation_shared_view, 0));
            SP_LOG("    observation_shared[1]: ", Std::at(observation_shared_view, 1));
            SP_LOG("    observation_shared[2]: ", Std::at(observation_shared_view, 2));
            SP_LOG("    out_location:          ", out_location.getObj().X, " ", out_location.getObj().Y, " ", out_location.getObj().Z);
            SP_LOG("    out_rotation:          ", out_rotation.getObj().Pitch, " ", out_rotation.getObj().Yaw, " ", out_rotation.getObj().Roll);
            SP_LOG("    info:                  ", return_values.info_);
        }
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void CreateObjects() const
    {
        static int i = 1;

        std::string in_vec_string = Std::toString("{", "\"x\": ", 1.1*i, ", \"y\": ", 2.2*i, ", \"z\": ", 3.3*i, "}");
        std::map<std::string, std::string> in_named_arg_strings = {{"location", in_vec_string}, {"rotation", "{}"}};

        UnrealObj<FVector> location("location");
        UnrealObj<FRotator> rotation("rotation");
        std::vector<UnrealObjBase*> named_args = {location.getPtr(), rotation.getPtr()};

        // get object properties as strings for all of the UnrealObj objects in named_args
        std::map<std::string, std::string> out_named_arg_strings = UnrealObjUtils::getObjectPropertiesAsStrings(named_args);
        for (auto& [name, arg_string] : out_named_arg_strings) {
            SP_LOG(name);
            SP_LOG(arg_string);
        }

        // set object properties for all of the UnrealObj objects in named_args
        UnrealObjUtils::setObjectPropertiesFromStrings(named_args, in_named_arg_strings);

        // verify the UnrealObj objects have been updated
        out_named_arg_strings = UnrealObjUtils::getObjectPropertiesAsStrings(named_args);
        for (auto& [name, arg_string] : out_named_arg_strings) {
            SP_LOG(name);
            SP_LOG(arg_string);
        }

        SP_ASSERT(GetWorld());
        FActorSpawnParameters spawn_parameters;
        AActor* actor = GetWorld()->SpawnActor<AStaticMeshActor>(location.getObj(), rotation.getObj(), spawn_parameters);
        SP_ASSERT(actor);

        i++;
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void SubscribeToActorHitEvents() const
    {
        SP_LOG_CURRENT_FUNCTION();

        AStaticMeshActor* static_mesh_actor = UnrealUtils::findActorByName<AStaticMeshActor>(GetWorld(), "Debug/SM_Prop_04");
        SP_ASSERT(static_mesh_actor);

        std::vector<ASpActorHitManager*> sp_actor_hit_managers = UnrealUtils::findActorsByName<ASpActorHitManager>(GetWorld(), "Debug/ActorHitManager");
        if (sp_actor_hit_managers.empty()) {
            SP_LOG("    Couldn't find Debug/ActorHitManager, giving up...");
            return;
        }
        ASpActorHitManager* sp_actor_hit_manager = sp_actor_hit_managers.at(0);
        SP_ASSERT(sp_actor_hit_manager);

        UFunction* ufunction = UnrealUtils::findFunctionByName(sp_actor_hit_manager->GetClass(), "SubscribeToActor");
        SP_ASSERT(ufunction);
        UnrealUtils::callFunction(GetWorld(), sp_actor_hit_manager, ufunction, {{"Actor", UnrealUtils::toStringFromPtr(static_mesh_actor)}});
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void UnsubscribeFromActorHitEvents() const
    {
        SP_LOG_CURRENT_FUNCTION();

        AStaticMeshActor* static_mesh_actor = UnrealUtils::findActorByName<AStaticMeshActor>(GetWorld(), "Debug/SM_Prop_04");
        SP_ASSERT(static_mesh_actor);

        std::vector<ASpActorHitManager*> sp_actor_hit_managers = UnrealUtils::findActorsByName<ASpActorHitManager>(GetWorld(), "Debug/ActorHitManager");
        if (sp_actor_hit_managers.empty()) {
            SP_LOG("    Couldn't find Debug/ActorHitManager, giving up...");
            return;
        }
        ASpActorHitManager* sp_actor_hit_manager = sp_actor_hit_managers.at(0);
        SP_ASSERT(sp_actor_hit_manager);

        UFunction* ufunction = UnrealUtils::findFunctionByName(sp_actor_hit_manager->GetClass(), "UnsubscribeFromActor");
        SP_ASSERT(ufunction);
        UnrealUtils::callFunction(GetWorld(), sp_actor_hit_manager, ufunction, {{"Actor", UnrealUtils::toStringFromPtr(static_mesh_actor)}});
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void ReadPixels() const
    {
        SP_LOG_CURRENT_FUNCTION();

        std::vector<AActor*> actors = UnrealUtils::findActorsByName<AActor>(GetWorld(), "Debug/BP_Camera_Sensor");
        if (actors.empty()) {
            SP_LOG("    Couldn't find Debug/BP_Camera_Sensor, giving up...");
            return;
        }
        AActor* actor = actors.at(0);
        SP_ASSERT(actor);

        USpSceneCaptureComponent2D* sp_scene_capture_component_2d = UnrealUtils::getComponentByName<USpSceneCaptureComponent2D>(actor, "DefaultSceneRoot.final_tone_curve_hdr");
        SP_ASSERT(sp_scene_capture_component_2d);
        if (!sp_scene_capture_component_2d->IsInitialized()) {
            SP_LOG("    Debug/BP_Camera_Sensor:DefaultSceneRoot.final_tone_curve_hdr isn't initialized, giving up...");
            return;
        }

        USpFuncComponent* sp_func_component = UnrealUtils::getComponentByName<USpFuncComponent>(actor, "DefaultSceneRoot.final_tone_curve_hdr_.sp_func_component");
        SP_ASSERT(sp_func_component);

        SpFuncDataBundle args;

        // call SpFunc
        SpArrayUtils::validate(args.packed_arrays_, SpArraySharedMemoryUsageFlags::Arg);
        SpFuncDataBundle return_values = sp_func_component->callFunc("read_pixels", args);
        SpArrayUtils::validate(return_values.packed_arrays_, SpArraySharedMemoryUsageFlags::ReturnValue);

        SP_LOG("    return_values.packed_arrays_.at(\"data\").data_:                      ", Std::toStringFromPtr(return_values.packed_arrays_.at("data").data_.data()));
        SP_LOG("    return_values.packed_arrays_.at(\"data\").view_:                      ", Std::toStringFromPtr(return_values.packed_arrays_.at("data").view_));
        SP_LOG("    return_values.packed_arrays_.at(\"data\").data_source_:               ", Unreal::getEnumValue(return_values.packed_arrays_.at("data").data_source_));
        SP_LOG("    return_values.packed_arrays_.at(\"data\").data_type_:                 ", Unreal::getEnumValue(return_values.packed_arrays_.at("data").data_type_));
        SP_LOG("    return_values.packed_arrays_.at(\"data\").shared_memory_name_:        ", return_values.packed_arrays_.at("data").shared_memory_name_);
        SP_LOG("    return_values.packed_arrays_.at(\"data\").shared_memory_usage_flags_: ", Unreal::getEnumValue(return_values.packed_arrays_.at("data").shared_memory_usage_flags_));

        for (int i = 0; i < return_values.packed_arrays_.at("data").shape_.size(); i++) {
            SP_LOG("    return_values.packed_arrays_.at(\"data\").shape_:                     ", return_values.packed_arrays_.at("data").shape_.at(i));
        }

        void* view_ptr = return_values.packed_arrays_.at("data").view_;

        SP_LOG("    view_ptr:    ", Std::toStringFromPtr(view_ptr));
        SP_LOG("    view_ptr[0]: ", (int)(((uint8_t*)view_ptr)[0]));
        SP_LOG("    view_ptr[1]: ", (int)(((uint8_t*)view_ptr)[1]));
        SP_LOG("    view_ptr[2]: ", (int)(((uint8_t*)view_ptr)[2]));
        SP_LOG("    view_ptr[3]: ", (int)(((uint8_t*)view_ptr)[3]));
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void PrintLevelDebugInfo() const
    {
        SP_LOG_CURRENT_FUNCTION();

        UWorld* world = GetWorld();
        SP_ASSERT(world);

        SP_LOG("    Actors: ");
        std::map<std::string, AActor*> actors = UnrealUtils::findActorsAsMap(world);
        for (auto& [name, actor] : actors) {
            SP_LOG("        ", name);
        }
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void PrintActorDebugInfo() const
    {
        SP_LOG_CURRENT_FUNCTION();

        AStaticMeshActor* static_mesh_actor = UnrealUtils::findActorByName<AStaticMeshActor>(GetWorld(), "Debug/SM_Prop_04");
        SP_ASSERT(static_mesh_actor);
        SP_LOG("    Printing debug info for actor: ", UnrealUtils::getStableName(static_mesh_actor));

        SP_LOG("    Non-scene components: ");
        std::map<std::string, UActorComponent*> components = UnrealUtils::getComponentsAsMap(static_mesh_actor);
        for (auto& [name, component] : components) {
            if (!component->IsA(USceneComponent::StaticClass())) {
                SP_LOG("        ", name, " (", Unreal::getTypeAsString(component->GetClass()), ")");
            }
        }

        SP_LOG("    Scene components: ");
        USceneComponent* root_component = static_mesh_actor->GetRootComponent();
        if (root_component) {
            SP_LOG("        ", UnrealUtils::getStableName(root_component), " (", Unreal::getTypeAsString(root_component->GetClass()) + ")");
            std::map<std::string, USceneComponent*> scene_components = UnrealUtils::getChildrenComponentsAsMap(root_component);
            for (auto& [name, scene_component] : scene_components) {
                SP_LOG("        ", name, " (", Unreal::getTypeAsString(scene_component->GetClass()) + ")");
            }
        }

        UClass* uclass = static_mesh_actor->GetClass();
        SP_ASSERT(uclass);

        SP_LOG("    Type: ", Unreal::getTypeAsString(uclass));
        SP_LOG("    Meta type: ", Unreal::getTypeAsString(uclass->GetClass()));

        SP_LOG("    Type hierarchy: ");
        for (UClass* current_uclass = uclass; current_uclass; current_uclass = current_uclass->GetSuperClass()) {
            SP_LOG("        ", Unreal::getTypeAsString(current_uclass));
        }

        SP_LOG("    Functions: ");
        for (UClass* current_uclass = uclass; current_uclass; current_uclass = current_uclass->GetSuperClass()) {
            SP_LOG("        Functions for type: ", Unreal::getTypeAsString(current_uclass));
            std::map<std::string, UFunction*> ufunctions = UnrealUtils::findFunctionsAsMap(current_uclass, EFieldIterationFlags::IncludeDeprecated); // exclude base classes
            for (auto& [ufunction_name, ufunction] : ufunctions) {
                SP_LOG("            Function: ", ufunction_name);
                std::map<std::string, FProperty*> properties = UnrealUtils::findPropertiesAsMap(ufunction);
                for (auto& [property_name, property] : properties) {
                    if (property->HasAnyPropertyFlags(EPropertyFlags::CPF_Parm) && !property->HasAnyPropertyFlags(EPropertyFlags::CPF_ReturnParm)) {
                        SP_LOG("                Argument: ", property_name, " (", Unreal::getCppTypeAsString(property), ")");
                    }
                }
                for (auto& [property_name, property] : properties) {
                    if (property->HasAnyPropertyFlags(EPropertyFlags::CPF_Parm) && property->HasAnyPropertyFlags(EPropertyFlags::CPF_ReturnParm)) {
                        SP_LOG("                Return value: ", property_name, " (", Unreal::getCppTypeAsString(property), ")");
                    }
                }
                for (auto& [property_name, property] : properties) {
                    if (!property->HasAnyPropertyFlags(EPropertyFlags::CPF_Parm) && !property->HasAnyPropertyFlags(EPropertyFlags::CPF_ReturnParm)) {
                        SP_LOG("                Other property: ", property_name, " (", Unreal::getCppTypeAsString(property), ")");
                    }
                }
                for (auto& [property_name, property] : properties) {
                    if (!property->HasAnyPropertyFlags(EPropertyFlags::CPF_Parm) && property->HasAnyPropertyFlags(EPropertyFlags::CPF_ReturnParm)) {
                        SP_ASSERT(false);
                    }
                }
            }
        }

        SP_LOG("    Properties: ");
        for (UClass* current_uclass = uclass; current_uclass; current_uclass = current_uclass->GetSuperClass()) {
            SP_LOG("        Properties for type: ", Unreal::getTypeAsString(current_uclass));
            std::map<std::string, FProperty*> properties = UnrealUtils::findPropertiesAsMap(current_uclass, EFieldIterationFlags::IncludeDeprecated); // exclude base classes
            for (auto& [name, property] : properties) {
                SP_LOG("            Property: ", name, " (", Unreal::getCppTypeAsString(property), ")");
            }
        }
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void PrintAllClassesDebugInfo() const
    {
        SP_LOG_CURRENT_FUNCTION();

        UClass* uobject_static_class = nullptr;
        int num_functions = -1;
        int num_properties = -1;
        int total_num_functions = -1;
        int total_num_properties = -1;
        std::map<std::string, UClass*> uclasses;
        std::map<std::string, UScriptStruct*> ustructs;

        SP_LOG("Counting the number of functions and properties exposed to the Unreal Engine reflection system...");

        total_num_functions = 0;
        total_num_properties = 0;
        uclasses = {};

        uobject_static_class = UObject::StaticClass();
        SP_LOG("    Type: ", Unreal::getTypeAsString(uobject_static_class));
        SP_LOG("    Meta type: ", Unreal::getTypeAsString(uobject_static_class->GetClass()));

        num_functions = UnrealUtils::findFunctions(uobject_static_class, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
        num_properties = UnrealUtils::findProperties(uobject_static_class, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
        SP_LOG("        Class: UObject (", num_functions, " functions, ", num_properties, " properties)");
        total_num_functions += num_functions;
        total_num_properties += num_properties;

        uclasses = UnrealUtils::getDerivedClassesAsMap(uobject_static_class);
        SP_LOG("    Number of classes that derive from UObject: ", uclasses.size());

        for (auto& [uclass_name, uclass] : uclasses) {
            num_functions = UnrealUtils::findFunctions(uclass, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
            num_properties = UnrealUtils::findProperties(uclass, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
            SP_LOG("        Class: ", uclass_name, " (", num_functions, " functions, ", num_properties, " properties)");
            total_num_functions += num_functions;
            total_num_properties += num_properties;
        }

        ustructs = UnrealUtils::findStaticStructsByTypeAsMap<UScriptStruct>();
        SP_LOG("    Number of structs that are outside the UObject class hierarchy: ", ustructs.size());

        for (auto& [ustruct_name, ustruct] : ustructs) {
            num_properties = UnrealUtils::findProperties(ustruct, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
            SP_LOG("        Struct: ", ustruct_name, " (", num_properties, " properties)");
            total_num_properties += num_properties;
        }

        SP_LOG("    Total function count: ", total_num_functions);
        SP_LOG("    Total property count: ", total_num_properties);

        SP_LOG("Counting the number of functions and properties exposed to Unreal's editor-only Python library...");

        total_num_functions = 0;
        total_num_properties = 0;
        uclasses = {};

        uobject_static_class = UObject::StaticClass();
        SP_LOG("    Type: ", Unreal::getTypeAsString(uobject_static_class));
        SP_LOG("    Meta type: ", Unreal::getTypeAsString(uobject_static_class->GetClass()));

        EFunctionFlags function_flags = EFunctionFlags::FUNC_BlueprintCallable | EFunctionFlags::FUNC_BlueprintPure;
        EPropertyFlags property_flags = EPropertyFlags::CPF_BlueprintVisible | EPropertyFlags::CPF_BlueprintReadOnly | EPropertyFlags::CPF_BlueprintAssignable | EPropertyFlags::CPF_Edit;

        num_functions = UnrealUtils::findFunctionsByFlagsAny(uobject_static_class, function_flags, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
        num_properties = UnrealUtils::findPropertiesByFlagsAny(uobject_static_class, property_flags, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
        SP_LOG("        Class: UObject (", num_functions, " functions, ", num_properties, " properties)");
        total_num_functions += num_functions;
        total_num_properties += num_properties;

        uclasses = UnrealUtils::getDerivedClassesAsMap(uobject_static_class);
        SP_LOG("    Number of classes that derive from UObject: ", uclasses.size());

        for (auto& [uclass_name, uclass] : uclasses) {
            num_functions = UnrealUtils::findFunctionsByFlagsAny(uclass, function_flags, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
            num_properties = UnrealUtils::findPropertiesByFlagsAny(uclass, property_flags, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
            // SP_LOG("        Class: ", uclass_name, " (", num_functions, " functions, ", num_properties, " properties)");
            total_num_functions += num_functions;
            total_num_properties += num_properties;
        }

        ustructs = UnrealUtils::findStaticStructsByTypeAsMap<UScriptStruct>();
        SP_LOG("    Number of structs that are outside the UObject class hierarchy: ", ustructs.size());

        for (auto& [ustruct_name, ustruct] : ustructs) {
            num_properties = UnrealUtils::findPropertiesByFlagsAny(ustruct, property_flags, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
            // SP_LOG("        Struct: ", ustruct_name, " (", num_properties, " properties)");
            total_num_properties += num_properties;
        }

        SP_LOG("    Total function count: ", total_num_functions);
        SP_LOG("    Total property count: ", total_num_properties);

        SP_LOG("Counting the number of functions available through the AActor class...");

        total_num_functions = 0;
        uclasses = {};

        uobject_static_class = AActor::StaticClass();
        SP_LOG("    Type: ", Unreal::getTypeAsString(uobject_static_class));
        SP_LOG("    Meta type: ", Unreal::getTypeAsString(uobject_static_class->GetClass()));

        num_functions = UnrealUtils::findFunctions(uobject_static_class, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
        SP_LOG("        Class: AActor (", num_functions, " functions)");
        total_num_functions += num_functions;

        uclasses = UnrealUtils::getDerivedClassesAsMap(uobject_static_class);
        SP_LOG("    Number of classes that derive from AActor: ", uclasses.size());

        for (auto& [uclass_name, uclass] : uclasses) {
            num_functions = UnrealUtils::findFunctions(uclass, EFieldIterationFlags::IncludeDeprecated).size(); // exclude base classes
            SP_LOG("        Class: ", uclass_name, " (", num_functions, " functions)");
            total_num_functions += num_functions;
        }

        SP_LOG("    Total function count: ", total_num_functions);
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void TestReinterpretAsVectorOf() const
    {
        SP_LOG_CURRENT_FUNCTION();

        std::vector<uint8_t, SpAlignedAllocator<uint8_t, 32>> src;
        SP_LOG("src.size():     ", src.size());
        SP_LOG("src.capacity(): ", src.capacity());
        SP_LOG("src:");
        for (auto s : src) {
            SP_LOG(static_cast<int>(s));
        }
        SP_LOG();

        Std::resizeUninitialized(src, 8);

        SP_LOG("src.size():     ", src.size());
        SP_LOG("src.capacity(): ", src.capacity());
        SP_LOG("src:");
        for (auto s : src) {
            SP_LOG(static_cast<int>(s));
        }
        SP_LOG();

        src = {1, 0, 0, 0, 2, 0, 0, 0};
        src.reserve(12);

        SP_LOG("src.size():     ", src.size());
        SP_LOG("src.capacity(): ", src.capacity());
        SP_LOG("src:");
        for (auto s : src) {
            SP_LOG(static_cast<int>(s));
        }
        SP_LOG();

        // this fast variant requires dest to have the same allocator type (SpAlignedAllocator<..., 32>) as src
        std::vector<int, SpAlignedAllocator<int, 32>> src_as_int = Std::reinterpretAsVectorOf<int>(std::move(src));

        SP_LOG("src_as_int.size():     ", src_as_int.size());
        SP_LOG("src_as_int.capacity(): ", src_as_int.capacity());
        SP_LOG("src_as_int:");
        for (auto s : src_as_int) {
            SP_LOG(static_cast<int>(s));
        }
        SP_LOG();

        // in this case, we need to specify an allocator because otherwise std::vector<uint8_t> might be misaligned for storing int
        std::vector<uint8_t, SpAlignedAllocator<uint8_t, 32>> src_as_int_as_uint8 = Std::reinterpretAsVector<uint8_t, SpAlignedAllocator<uint8_t, 32>, int>(std::views::all(src_as_int));

        SP_LOG("src_as_int_as_uint8.size():     ", src_as_int_as_uint8.size());
        SP_LOG("src_as_int_as_uint8.capacity(): ", src_as_int_as_uint8.capacity());
        SP_LOG("src_as_int_as_uint8:");
        for (auto s : src_as_int_as_uint8) {
            SP_LOG(static_cast<int>(s));
        }
        SP_LOG();

        // in this case, we do not need to specify an allocator because std::vector<int> will always be correctly aligned for storing uint8_t
        std::vector<int> src_as_int_as_uint8_as_int = Std::reinterpretAsVector<int, uint8_t>(std::views::all(src_as_int_as_uint8));

        SP_LOG("src_as_int_as_uint8_as_int.size():     ", src_as_int_as_uint8_as_int.size());
        SP_LOG("src_as_int_as_uint8_as_int.capacity(): ", src_as_int_as_uint8_as_int.capacity());
        SP_LOG("src_as_int_as_uint8_as_int:");
        for (auto s : src_as_int_as_uint8_as_int) {
            SP_LOG(static_cast<int>(s));
        }
        SP_LOG();
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void TestInt64() // can't be const
    {
        SP_LOG_CURRENT_FUNCTION();

        UFunction* ufunction = nullptr;
        std::map<std::string, std::string> args;
        std::map<std::string, SpPropertyValue> return_values;

        // Boundary values that exceed 2^53 and therefore cannot round-trip through a double. INT64_MAX and UINT64_MAX
        // are the exact values we expect to see echoed back if precision is preserved end to end.
        std::string int64_max_string = std::to_string(INT64_MAX);   // 9223372036854775807
        std::string int64_min_string = std::to_string(INT64_MIN);   // -9223372036854775808
        std::string uint64_max_string = std::to_string(UINT64_MAX); // 18446744073709551615

        args = {{"Arg0", int64_max_string}};
        ufunction = UnrealUtils::findFunctionByName(this->GetClass(), "GetInt64");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), this, ufunction, args);
        SP_LOG("GetInt64  in:  ", int64_max_string);
        SP_LOG("GetInt64  out: ", return_values.at("ReturnValue").value_, " (", return_values.at("ReturnValue").type_id_, ")");

        args = {{"Arg0", uint64_max_string}};
        ufunction = UnrealUtils::findFunctionByName(this->GetClass(), "GetUInt64");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), this, ufunction, args);
        SP_LOG("GetUInt64 in:  ", uint64_max_string);
        SP_LOG("GetUInt64 out: ", return_values.at("ReturnValue").value_, " (", return_values.at("ReturnValue").type_id_, ")");

        std::string int64_array_string = "[ " + int64_max_string + ", " + int64_min_string + ", 0 ]";
        args = {{"Arg0", int64_array_string}};
        ufunction = UnrealUtils::findFunctionByName(this->GetClass(), "GetArrayOfInt64");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), this, ufunction, args);
        SP_LOG("GetArrayOfInt64  in:  ", int64_array_string);
        SP_LOG("GetArrayOfInt64  out: ", return_values.at("ReturnValue").value_, " (", return_values.at("ReturnValue").type_id_, ")");

        std::string uint64_array_string = "[ " + uint64_max_string + ", 0 ]";
        args = {{"Arg0", uint64_array_string}};
        ufunction = UnrealUtils::findFunctionByName(this->GetClass(), "GetArrayOfUInt64");
        SP_ASSERT(ufunction);
        return_values = UnrealUtils::callFunction(GetWorld(), this, ufunction, args);
        SP_LOG("GetArrayOfUInt64 in:  ", uint64_array_string);
        SP_LOG("GetArrayOfUInt64 out: ", return_values.at("ReturnValue").value_, " (", return_values.at("ReturnValue").type_id_, ")");
    }

    UFUNCTION(BlueprintCallable, CallInEditor, Category="SPEAR")
    void TestFixedSizeArrays() // can't be const
    {
        SP_LOG_CURRENT_FUNCTION();

        SpPropertyDesc property_desc;
        SpPropertyValue property_value;

        // Get and set entire fixed-size arrays. We expect the type_id_ of an entire fixed-size array to include
        // the array size (e.g., float[3]).

        std::vector<std::pair<std::string, std::string>> property_names_and_strings = {
            {"FixedSizeArrayOfFloats",  "[1.5, 2.5, 3.5]"},
            {"FixedSizeArrayOfStrings", "[\"hello\", \"\\\"world\\\"\"]"},
            {"FixedSizeArrayOfVectors", "[{\"X\": 1.0, \"Y\": 2.0, \"Z\": 3.0}, {\"X\": 4.0, \"Y\": 5.0, \"Z\": 6.0}]"},
            {"FixedSizeArrayOfInt64",   "[" + std::to_string(INT64_MAX) + ", " + std::to_string(INT64_MIN) + "]"}};

        for (auto& [property_name, string] : property_names_and_strings) {
            property_desc = UnrealUtils::resolveProperty(this, property_name);
            property_value = UnrealUtils::getPropertyValueAsString(property_desc);
            SP_LOG(property_name, " before: ", property_value.value_, " (", property_value.type_id_, ")");
            UnrealUtils::setPropertyValueFromString(property_desc, string);
            property_value = UnrealUtils::getPropertyValueAsString(property_desc);
            SP_LOG(property_name, " after:  ", property_value.value_, " (", property_value.type_id_, ")");
        }

        // Get and set individual elements. We expect the type_id_ of an element to not include the array size.
        // Strings with special characters exercise quoting and escaping for individual elements.

        std::vector<std::pair<std::string, std::string>> element_property_names_and_strings = {
            {"FixedSizeArrayOfFloats[1]",  "20.5"},
            {"FixedSizeArrayOfStrings[1]", "\"new\"\nworld"},
            {"FixedSizeArrayOfVectors[1]", "{\"X\": 40.0, \"Y\": 50.0, \"Z\": 60.0}"},
            {"FixedSizeArrayOfInt64[1]",   std::to_string(INT64_MAX)}};

        for (auto& [property_name, string] : element_property_names_and_strings) {
            property_desc = UnrealUtils::resolveProperty(this, property_name);
            property_value = UnrealUtils::getPropertyValueAsString(property_desc);
            SP_LOG(property_name, " before: ", property_value.value_, " (", property_value.type_id_, ")");
            UnrealUtils::setPropertyValueFromString(property_desc, string);
            property_value = UnrealUtils::getPropertyValueAsString(property_desc);
            SP_LOG(property_name, " after:  ", property_value.value_, " (", property_value.type_id_, ")");
        }

        // Traverse into an element of a fixed-size array of structs.

        property_desc = UnrealUtils::resolveProperty(this, "FixedSizeArrayOfVectors[0].Z");
        property_value = UnrealUtils::getPropertyValueAsString(property_desc);
        SP_LOG("FixedSizeArrayOfVectors[0].Z before: ", property_value.value_, " (", property_value.type_id_, ")");
        UnrealUtils::setPropertyValueFromString(property_desc, "300.0");
        property_value = UnrealUtils::getPropertyValueAsString(property_desc);
        SP_LOG("FixedSizeArrayOfVectors[0].Z after:  ", property_value.value_, " (", property_value.type_id_, ")");

        // Verify that individual element updates are reflected in the entire fixed-size arrays. Then get all of our
        // object's properties, which calls FJsonObjectConverter directly, so we can compare our formatting of
        // fixed-size arrays to Unreal's formatting. Note that Unreal's formatting will lose precision for int64.

        for (auto& [property_name, string] : property_names_and_strings) {
            property_value = UnrealUtils::getPropertyValueAsString(UnrealUtils::resolveProperty(this, property_name));
            SP_LOG(property_name, " final:  ", property_value.value_, " (", property_value.type_id_, ")");
        }

        SP_LOG(UnrealUtils::getObjectPropertiesAsString(this));
    }

    // not intended to be BlueprintCallable

    UFUNCTION()
    FString GetString(FString Arg0, bool Arg1, int Arg2, FVector Arg3) const
    {
        SP_LOG_CURRENT_FUNCTION();
        return FString("    GetString return value.");
    }

    UFUNCTION()
    int64 GetInt64(int64 Arg0) const // echoes Arg0 so we can verify exact round-trips
    {
        SP_LOG_CURRENT_FUNCTION();
        return Arg0;
    }

    UFUNCTION()
    uint64 GetUInt64(uint64 Arg0) const // echoes Arg0 so we can verify exact round-trips
    {
        SP_LOG_CURRENT_FUNCTION();
        return Arg0;
    }

    UFUNCTION()
    TArray<int64> GetArrayOfInt64(TArray<int64> Arg0) const // echoes Arg0 to exercise the container arg + return path
    {
        SP_LOG_CURRENT_FUNCTION();
        return Arg0;
    }

    UFUNCTION()
    TArray<uint64> GetArrayOfUInt64(TArray<uint64> Arg0) const // echoes Arg0 to exercise the container arg + return path
    {
        SP_LOG_CURRENT_FUNCTION();
        return Arg0;
    }

    UFUNCTION()
    FVector GetVector(FString Arg0, bool Arg1, int Arg2, FVector& Arg3) const
    {
        SP_LOG_CURRENT_FUNCTION();
        Arg3 = FVector(1.11, 2.22, 3.33);
        return FVector(9.87, 6.54, 3.21);
    }

    UFUNCTION()
    static UObject* GetWorldContextObject(const UObject* WorldContextObject, FString Arg0, bool Arg1)
    {
        SP_LOG_CURRENT_FUNCTION();
        return const_cast<UObject*>(WorldContextObject);
    }

    UFUNCTION()
    static void UpdateData(TMap<FString, FVector>& InMapFromStringToVector, TArray<FVector>& InArrayOfVectors)
    {
        SP_LOG_CURRENT_FUNCTION();
        FVector vec(1.23, 4.56, 7.89);
        InMapFromStringToVector.Add(Unreal::toFString("Hello"), 1.0*vec);
        InMapFromStringToVector.Add(Unreal::toFString("World"), 2.0*vec);
        InArrayOfVectors.Add(FVector(1.0, 2.0, 3.0));
        InArrayOfVectors.Add(FVector(4.0, 5.0, 6.0));
    }

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    TObjectPtr<USpFuncComponent> SpFuncComponent = nullptr;

    // not intended to be Blueprint-accessible

    UPROPERTY()
    FString MyString;

    UPROPERTY()
    TArray<int> ArrayOfInts;

    UPROPERTY()
    TArray<FVector> ArrayOfVectors;

    UPROPERTY()
    TArray<FString> ArrayOfStrings;

    UPROPERTY()
    TArray<UObject*> ArrayOfPointers;

    UPROPERTY()
    TArray<ESpDebugManagerEnum> ArrayOfEnums;

    UPROPERTY()
    TMap<int, int> MapFromIntToInt;

    UPROPERTY()
    TMap<FString, FVector> MapFromStringToVector;

    UPROPERTY()
    TSet<FString> SetOfStrings;

    UPROPERTY()
    float FixedSizeArrayOfFloats[3];

    UPROPERTY()
    FString FixedSizeArrayOfStrings[2];

    UPROPERTY()
    FVector FixedSizeArrayOfVectors[2];

    UPROPERTY()
    int64 FixedSizeArrayOfInt64[2];

    std::unique_ptr<SharedMemoryRegion> shared_memory_region_;
    SpArraySharedMemoryView shared_memory_view_;
};
