//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <string>

#include <Components/PrimitiveComponent.h>
#include <Components/SceneComponent.h>
#include <Containers/UnrealString.h>        // FString
#include <Engine/EngineTypes.h>             // EEndPlayReason
#include <GameFramework/Actor.h>
#include <Math/Rotator.h>
#include <Math/Vector.h>
#include <UObject/ObjectMacros.h>           // GENERATED_BODY, UCLASS, UPROPERTY
#include <UObject/ObjectPtr.h>              // TObjectPtr
#include <UObject/WeakObjectPtrTemplates.h> // TWeakObjectPtr

#include "SpCore/Assert.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

#include "SpUnrealTypes/SpUserInputComponent.h"

#include "SpBasicKeyboardControlComponent.generated.h"

// We need meta=(BlueprintSpawnableComponent) for the component to show up when using the "+Add" button in the editor.
UCLASS(ClassGroup="SPEAR", HideCategories=(Activation, AssetUserData, Collision, Cooking, LOD, Navigation, Physics, Rendering, Tags), meta=(BlueprintSpawnableComponent))
class USpBasicKeyboardControlComponent : public USceneComponent
{
    GENERATED_BODY()
public:
    USpBasicKeyboardControlComponent()
    {
        SpUserInputComponent = UnrealUtils::createSceneComponentInsideOwnerConstructor<USpUserInputComponent>(this, "sp_user_input_component");
        SP_ASSERT(SpUserInputComponent);
    }

    ~USpBasicKeyboardControlComponent() = default;

    // UActorComponent interface
    void BeginPlay() override
    {
        UActorComponent::BeginPlay();

        if (!AddRotationComponentPath.IsEmpty()) {
            auto [_, add_rotation_component] = UnrealUtils::findActorAndComponentByPath<AActor, USceneComponent>(GetWorld(), GetOwner(), Unreal::toStdString(AddRotationComponentPath));
            add_rotation_component_ = add_rotation_component;
            AddRotationComponent = Unreal::toFString(UnrealUtils::getStableName(add_rotation_component));
        }

        if (!AddForceTargetComponentPath.IsEmpty()) {
            auto [_, add_force_target_component] = UnrealUtils::findActorAndComponentByPath<AActor, UPrimitiveComponent>(GetWorld(), GetOwner(), Unreal::toStdString(AddForceTargetComponentPath));
            add_force_target_component_ = add_force_target_component;
            AddForceTargetComponent = Unreal::toFString(UnrealUtils::getStableName(add_force_target_component));
        }

        if (!AddForceRotationComponentPath.IsEmpty()) {
            auto [_, add_force_rotation_component] = UnrealUtils::findActorAndComponentByPath<AActor, USceneComponent>(GetWorld(), GetOwner(), Unreal::toStdString(AddForceRotationComponentPath));
            add_force_rotation_component_ = add_force_rotation_component;
            AddForceRotationComponent = Unreal::toFString(UnrealUtils::getStableName(add_force_rotation_component));
        }

        SpUserInputComponent->subscribeToUserInputs({"One", "Two", "Three", "Four"});
        SpUserInputComponent->setHandleUserInputFunc([this](const std::string& key, float axis_value) -> void {
            if (key == "One" && Unreal::isSet(add_rotation_component_)) {
                USceneComponent* add_rotation_component = Unreal::toPtr(add_rotation_component_);
                SP_ASSERT(add_rotation_component);
                add_rotation_component->AddRelativeRotation(FRotator(0.0, -2.0, 0.0)); // could be a UPROPERTY
            }

            if (key == "Two" && Unreal::isSet(add_rotation_component_)) {
                USceneComponent* add_rotation_component = Unreal::toPtr(add_rotation_component_);
                SP_ASSERT(add_rotation_component);
                add_rotation_component->AddRelativeRotation(FRotator(0.0, 2.0, 0.0)); // could be a UPROPERTY
            }

            if (key == "Three" && Unreal::isSet(add_force_target_component_)) {
                UPrimitiveComponent* add_force_target_component = Unreal::toPtr(add_force_target_component_);
                SP_ASSERT(add_force_target_component);

                FVector force = FVector(-1000.0, 0.0, 0.0); // could be a UPROPERTY
                if (Unreal::isSet(add_force_rotation_component_)) {
                    USceneComponent* add_force_rotation_component = Unreal::toPtr(add_force_rotation_component_);
                    SP_ASSERT(add_force_rotation_component);
                    force = add_force_rotation_component->K2_GetComponentRotation().RotateVector(force);
                }

                add_force_target_component->AddForce(force);
            }

            if (key == "Four" && Unreal::isSet(add_force_target_component_)) {
                UPrimitiveComponent* add_force_target_component = Unreal::toPtr(add_force_target_component_);
                SP_ASSERT(add_force_target_component);

                FVector force = FVector(1000.0, 0.0, 0.0); // could be a UPROPERTY
                if (Unreal::isSet(add_force_rotation_component_)) {
                    USceneComponent* add_force_rotation_component = Unreal::toPtr(add_force_rotation_component_);
                    SP_ASSERT(add_force_rotation_component);
                    force = add_force_rotation_component->K2_GetComponentRotation().RotateVector(force);
                }

                add_force_target_component->AddForce(force);
            }
        });
    }

    void EndPlay(const EEndPlayReason::Type end_play_reason) override
    {
        SpUserInputComponent->setHandleUserInputFunc(nullptr);
        SpUserInputComponent->unsubscribeFromUserInputs({"One", "Two", "Three", "Four"});

        AddForceRotationComponent = Unreal::toFString("");
        add_force_rotation_component_ = nullptr;

        AddForceTargetComponent = Unreal::toFString("");
        add_force_target_component_ = nullptr;

        AddRotationComponent = Unreal::toFString("");
        add_rotation_component_ = nullptr;

        UActorComponent::EndPlay(end_play_reason);
    }

    // Specifies a component (whose path is AddRotationComponentPath) to add a rotation to.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    FString AddRotationComponentPath;
    UPROPERTY(Transient, VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString AddRotationComponent;

    // Specifies a component (whose path is AddForceTargetComponentPath) to apply a force to, optionally mapping
    // the force vector into world-space from the component-space of another component (whose path is AddForceRotationComponentPath).
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    FString AddForceTargetComponentPath;
    UPROPERTY(Transient, VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString AddForceTargetComponent;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SPEAR")
    FString AddForceRotationComponentPath;
    UPROPERTY(Transient, VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    FString AddForceRotationComponent;

    // Required for custom debug keyboard commands.
    UPROPERTY(Transient, VisibleAnywhere, BlueprintReadOnly, Category="SPEAR")
    TObjectPtr<USpUserInputComponent> SpUserInputComponent = nullptr;

private:
    TWeakObjectPtr<USceneComponent> add_rotation_component_;

    TWeakObjectPtr<UPrimitiveComponent> add_force_target_component_;
    TWeakObjectPtr<USceneComponent> add_force_rotation_component_;
};
