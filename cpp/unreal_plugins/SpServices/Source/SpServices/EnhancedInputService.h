//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <memory>  // std::unique_ptr
#include <string>
#include <utility> // std::move
#include <vector>

#include <Containers/Array.h>
#include <Engine/EngineBaseTypes.h>  // EInputEvent
#include <EnhancedInputComponent.h>  // FEnhancedInputActionEventBinding, FInputDebugKeyBinding, UEnhancedInputComponent
#include <EnhancedInputSubsystems.h> // UEnhancedInputLocalPlayerSubsystem
#include <Framework/Commands/InputChord.h>
#include <GameFramework/Actor.h>     // AActor
#include <InputAction.h>             // FInputActionInstance
#include <InputActionValue.h>        // EInputActionValueType
#include <InputModifiers.h>          // UInputModifier
#include <InputTriggers.h>           // ETriggerEvent, UInputTrigger
#include <Math/Vector.h>
#include <UObject/ObjectMacros.h>    // GENERATED_BODY, UPROPERTY, USTRUCT
#include <UObject/ObjectPtr.h>

#include "SpCore/Assert.h"
#include "SpCore/Config.h"
#include "SpCore/Log.h"
#include "SpCore/Std.h"
#include "SpCore/Unreal.h"
#include "SpCore/UnrealUtils.h"

#include "SpServices/EntryPointBinder.h"
#include "SpServices/Service.h"

#include "EnhancedInputService.generated.h"

// This struct is intended to be identical to Unreal's FInputActionValue struct, see Engine/Plugins/EnhancedInput/Source/EnhancedInput/Public/InputActionValue.h
USTRUCT() // not intended to be Blueprint-accessible
struct FSpInputActionValue
{
    GENERATED_BODY()

    UPROPERTY()
    FVector Value = FVector::ZeroVector;

    UPROPERTY()
    EInputActionValueType ValueType = EInputActionValueType::Axis3D;
};

USTRUCT() // not intended to be Blueprint-accessible
struct FSpInputActionInstance : public FInputActionInstance
{
    GENERATED_BODY()

    // these set functions are needed to access protected data in FInputActionInstance
    void setInputActionValue(const FInputActionValue& input_action_value) { Value = input_action_value; }
    void setModifiers(const TArray<TObjectPtr<UInputModifier>>& modifiers) { Modifiers = modifiers; }
    void setTriggers(const TArray<TObjectPtr<UInputTrigger>>& triggers) { Triggers = triggers; }
};

class EnhancedInputService : public Service
{
public:
    EnhancedInputService() = delete;
    EnhancedInputService(CUnrealEntryPointBinder auto* unreal_entry_point_binder)
    {
        SP_LOG_CURRENT_FUNCTION();

        SP_ASSERT(unreal_entry_point_binder);

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("enhanced_input_service", "inject_input",
            [this](
                SpHandle& enhanced_input_subsystem,
                SpHandle& input_action,
                std::string& input_action_value_string,
                std::vector<SpHandle>& modifiers,
                std::vector<SpHandle>& triggers) -> void {

                UEnhancedInputLocalPlayerSubsystem* enhanced_input_subsystem_ptr = UnrealUtils::toPtr<UEnhancedInputLocalPlayerSubsystem>(enhanced_input_subsystem);
                SP_ASSERT(enhanced_input_subsystem_ptr);

                FSpInputActionValue sp_input_action_value;
                UnrealUtils::setObjectPropertiesFromString(&sp_input_action_value, FSpInputActionValue::StaticStruct(), input_action_value_string);
                FInputActionValue input_action_value(sp_input_action_value.ValueType, sp_input_action_value.Value);

                enhanced_input_subsystem_ptr->InjectInputForAction(
                    UnrealUtils::toPtr<UInputAction>(input_action),
                    input_action_value,
                    Unreal::toTArray(UnrealUtils::toPtr<UInputModifier>(std::move(modifiers))),
                    Unreal::toTArray(UnrealUtils::toPtr<UInputTrigger>(std::move(triggers))));
            });

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("enhanced_input_service", "inject_input_for_actor",
            [this](
                SpHandle& actor,
                std::string& input_action_name,
                std::string& trigger_event_string,
                std::string& input_action_value_string,
                std::string& input_action_instance_string,
                std::vector<SpHandle>& modifiers,
                std::vector<SpHandle>& triggers) -> void {

                UEnhancedInputComponent* enhanced_input_component = getEnhancedInputComponent(actor);
                if (!enhanced_input_component) {
                    return;
                }

                ETriggerEvent trigger_event = Unreal::getEnumValueFromString<ETriggerEvent>(trigger_event_string);

                TArray<TObjectPtr<UInputModifier>> modifiers_tarray = Unreal::toTArrayOf<TObjectPtr<UInputModifier>>(UnrealUtils::toPtr<UInputModifier>(std::move(modifiers)));
                TArray<TObjectPtr<UInputTrigger>> triggers_tarray = Unreal::toTArrayOf<TObjectPtr<UInputTrigger>>(UnrealUtils::toPtr<UInputTrigger>(std::move(triggers)));

                FSpInputActionValue sp_input_action_value;
                UnrealUtils::setObjectPropertiesFromString(&sp_input_action_value, FSpInputActionValue::StaticStruct(), input_action_value_string);
                FInputActionValue input_action_value(sp_input_action_value.ValueType, sp_input_action_value.Value);

                FSpInputActionInstance sp_input_action_instance;
                UnrealUtils::setObjectPropertiesFromString(&sp_input_action_instance, FSpInputActionInstance::StaticStruct(), input_action_instance_string);

                // The internal FInputActionValue in FInputActionInstance isn't exposed to the property
                // system, so we handle it separately using this set function.
                sp_input_action_instance.setInputActionValue(input_action_value);

                // setObjectPropertiesFromString(...) can't be used to set pointers, so we handle modifiers
                // and triggers separately. We could use UnrealUtils::setPropertyValueFromString(...) to do
                // this, but instead we choose to do it directly through these set functions that we define
                // on our FSpInputActionInstance class, which derives from FInputActionInstance to access
                // protected member variables.
                sp_input_action_instance.setModifiers(modifiers_tarray);
                sp_input_action_instance.setTriggers(triggers_tarray);

                for (const auto& event_binding : enhanced_input_component->GetActionEventBindings()) {
                    const UInputAction* input_action = event_binding->GetAction();
                    SP_ASSERT(input_action);

                    if (Config::get<bool>("SP_SERVICES.ENHANCED_INPUT_SERVICE.PRINT_INJECT_DEBUG_INFO")) {
                        SP_LOG(Unreal::getUnrealName(input_action));
                        SP_LOG(Unreal::getStringFromEnumValue(event_binding->GetTriggerEvent()));
                        SP_LOG();
                    }

                    if (Unreal::isNamed(input_action, input_action_name) && trigger_event == event_binding->GetTriggerEvent()) {

                        // SourceAction is a private member variable on FInputActionInstance, but it is
                        // accessible through Unreal's property system, so we can still get and set it.
                        SpPropertyDesc property_desc = UnrealUtils::resolveProperty(&sp_input_action_instance, FSpInputActionInstance::StaticStruct(), "SourceAction");
                        UnrealUtils::setPropertyValueFromString(property_desc, UnrealUtils::toStringFromPtr(input_action));

                        event_binding->Execute(sp_input_action_instance);
                    }
                }
            });

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("enhanced_input_service", "inject_debug_key_for_actor",
            [this](
                SpHandle& actor,
                std::string& chord_string,
                std::string& key_event_string,
                std::string& input_action_value_string) -> void {

                UEnhancedInputComponent* enhanced_input_component = getEnhancedInputComponent(actor);
                if (!enhanced_input_component) {
                    return;
                }

                FInputChord chord;
                UnrealUtils::setObjectPropertiesFromString(&chord, FInputChord::StaticStruct(), chord_string);

                EInputEvent key_event = Unreal::getEnumValueFromString<EInputEvent>(key_event_string);

                FSpInputActionValue sp_input_action_value;
                UnrealUtils::setObjectPropertiesFromString(&sp_input_action_value, FSpInputActionValue::StaticStruct(), input_action_value_string);
                FInputActionValue input_action_value(sp_input_action_value.ValueType, sp_input_action_value.Value);

                for (const auto& debug_key_binding : enhanced_input_component->GetDebugKeyBindings()) {

                    if (Config::get<bool>("SP_SERVICES.ENHANCED_INPUT_SERVICE.PRINT_INJECT_DEBUG_INFO")) {
                        SP_LOG(UnrealUtils::getObjectPropertiesAsString(&(debug_key_binding->Chord), FInputChord::StaticStruct()));
                        SP_LOG(Unreal::getStringFromEnumValue(debug_key_binding->KeyEvent.GetValue()));
                        SP_LOG();
                    }

                    if (chord == debug_key_binding->Chord && key_event == debug_key_binding->KeyEvent.GetValue()) {
                        debug_key_binding->Execute(input_action_value);
                    }
                }
            });
    }

    ~EnhancedInputService() override
    {
        SP_LOG_CURRENT_FUNCTION();
    }

    template <CUnrealEntryPointBinder TEntryPointBinder>
    static std::unique_ptr<EnhancedInputService> create(TEntryPointBinder* unreal_entry_point_binder);

private:
    static UEnhancedInputComponent* getEnhancedInputComponent(SpHandle& actor)
    {
        AActor* actor_ptr = UnrealUtils::toPtr<AActor>(actor);
        std::vector<UEnhancedInputComponent*> enhanced_input_components = UnrealUtils::getComponentsByType<UEnhancedInputComponent>(actor_ptr);
        if (enhanced_input_components.size() != 1) {
            SP_LOG_CURRENT_FUNCTION();
            SP_LOG("    Couldn't find a unique UEnhancedInputComponent on actor ", UnrealUtils::getStableName(actor_ptr), ", giving up...");
            return nullptr;
        } else {
            return enhanced_input_components.at(0);
        }
    }
};
