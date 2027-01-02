//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <stdint.h> // int64_t

#include <concepts>    // std::constructible_from, std::derived_from, std::same_as
#include <map>
#include <ranges>      // std::views::transform
#include <string>
#include <type_traits> // std::remove_pointer_t, std::underlying_type_t
#include <utility>     // std::forward
#include <vector>

#include <Components/ActorComponent.h>
#include <Components/SceneCaptureComponent.h> // FEngineShowFlagsSetting
#include <Components/SceneComponent.h>
#include <Containers/Array.h>
#include <Containers/Map.h>
#include <Containers/StringView.h>            // FStringView
#include <Containers/UnrealString.h>          // FString::operator*
#include <CoreGlobals.h>                      // IsInGameThread
#include <Engine/Engine.h>                    // GEngine
#include <Engine/LocalPlayer.h>
#include <Engine/World.h>
#include <GameFramework/Actor.h>
#include <GameFramework/PlayerController.h>
#include <HAL/IConsoleManager.h>              // ECVF_SetByCode, ECVF_SetByMask, EConsoleVariableFlags, IConsoleManager, IConsoleVariable
#include <HAL/Platform.h>                     // int32, int64, SPCORE_API, TCHAR, uint32
#include <Internationalization/Text.h>        // FText
#include <ShowFlags.h>                        // FEngineShowFlags
#include <StructUtils/UserDefinedStruct.h>
#include <Subsystems/EngineSubsystem.h>
#include <Subsystems/Subsystem.h>
#include <UObject/Class.h>                    // EGetByNameFlags, TBaseStructure, UClass, UEnum, UFunction, UScriptStruct, UStruct
#include <UObject/NameTypes.h>                // FName
#include <UObject/Object.h>                   // UObject
#include <UObject/Package.h>                  // UPackage
#include <UObject/ReflectedTypeAccessors.h>   // StaticEnum
#include <UObject/SoftObjectPath.h>           // FSoftObjectPath
#include <UObject/UnrealType.h>               // FProperty
#include <UObject/WeakObjectPtrTemplates.h>   // TWeakObjectPtr

#if WITH_EDITOR // defined in an auto-generated header
    #include <Editor.h> // GEditor
    #include <EditorSubsystem.h>
#endif

#include "SpCore/Assert.h"
#include "SpCore/Std.h"

//
// Concepts for Unreal objects
//

// In the CStruct and CClass concepts below, there does not seem to be a clean way to encode the desired
// std::derived_from<...> relationships directly in the requires(...) { ... } statement of each concept. This
// is because, e.g., the type TStruct is implicitly passed as the first template parameter to std::derived_from<...>,
// but we actually need the type std::remove_pointer_t<TStruct> to be passed instead, in order for std::derived_from<...>
// to behave as expected. So we encode the std::derived_from<...> constraint outside the requires(...) { ... }
// statement in each concept, where we can manipulate TStruct and TClass more freely.

template <typename TConsoleVariableValue>
concept CConsoleVariableValue =
    std::same_as<TConsoleVariableValue, bool> ||
    std::same_as<TConsoleVariableValue, int> ||
    std::same_as<TConsoleVariableValue, float> ||
    std::same_as<TConsoleVariableValue, std::string>;

template <typename TEnum>
concept CEnum =
    requires () {
        { StaticEnum<TEnum>() } -> std::same_as<UEnum*>;
    };

template <typename TObject>
concept CNonObject =
    !std::derived_from<TObject, UObject>;

template <typename TObject>
concept CObject =
    std::derived_from<TObject, UObject>;

template <typename TStaticStruct>
concept CStaticStruct =
    std::derived_from<TStaticStruct, UStruct> &&
    !std::derived_from<TStaticStruct, UFunction>;

template <typename TStruct>
concept CStruct =
    requires () {
        { TStruct::StaticStruct() }; // can't use std::same_as<UStruct*> because the type of the returned pointer might be derived from UStruct
    } &&
    std::derived_from<std::remove_pointer_t<decltype(TStruct::StaticStruct())>, UStruct>;

template <typename TClass>
concept CClass =
    CObject<TClass> &&
    requires () {
        { TClass::StaticClass() }; // can't use std::same_as<UClass*> because the type of the returned pointer might be derived from UClass
    } &&
    std::derived_from<std::remove_pointer_t<decltype(TClass::StaticClass())>, UClass>;

template <typename TInterface>
concept CInterface =
    CNonObject<TInterface> &&
    requires (TInterface interface) {
        { TInterface::UClassType::StaticClass() }; // can't use std::same_as<UClass*> because the type of the returned pointer might be derived from UClass
    } &&
    std::derived_from<std::remove_pointer_t<decltype(TInterface::UClassType::StaticClass())>, UClass>;

template <typename TSpecialStruct>
concept CSpecialStruct =
        !(CStruct<TSpecialStruct> || CClass<TSpecialStruct> || CInterface<TSpecialStruct>) &&
        requires () {
            { TBaseStructure<TSpecialStruct>::Get() } -> std::same_as<UScriptStruct*>;
        };

template <typename TReflectable>
concept CReflectable =
    (CSpecialStruct<TReflectable> || CStruct<TReflectable> || CClass<TReflectable> || CInterface<TReflectable>);

template <typename TComponent>
concept CComponent =
    CObject<TComponent> &&
    std::derived_from<TComponent, UActorComponent>;

template <typename TNonSceneComponent>
concept CNonSceneComponent =
    CComponent<TNonSceneComponent> &&
    !std::derived_from<TNonSceneComponent, USceneComponent>;

template <typename TSceneComponent>
concept CSceneComponent =
    CComponent<TSceneComponent> &&
    std::derived_from<TSceneComponent, USceneComponent>;

template <typename TActor>
concept CActor =
    CObject<TActor> &&
    std::derived_from<TActor, AActor>;

template <typename TParent>
concept CParent =
    CActor<TParent> || CSceneComponent<TParent>;

template <typename TFNameObject>
concept CFNameObject =
    requires (TFNameObject fname_object) {
        { fname_object.GetFName() } -> std::same_as<FName>;
    };

template <typename TNameIsFNameObject>
concept CNameIsFNameObject =
    !CFNameObject<TNameIsFNameObject> &&
    requires (TNameIsFNameObject name_is_fname_object) {
        { name_is_fname_object.GetName() } -> std::same_as<FName>;
    };

template <typename TNameIsFStringObject>
concept CNameIsFStringObject =
    !CFNameObject<TNameIsFStringObject> &&
    requires (TNameIsFStringObject name_is_fstring_object) {
        { name_is_fstring_object.GetName() } -> std::same_as<FString>;
    };

template <typename TNameableObject>
concept CNameableObject =
    CFNameObject<TNameableObject> || CNameIsFNameObject<TNameableObject> || CNameIsFStringObject<TNameableObject>;

template <typename TMappableNameObject>
concept CMappableNameObject =
    CNameableObject<TMappableNameObject> &&
    !CStaticStruct<TMappableNameObject> &&
    !CComponent<TMappableNameObject> &&
    !CActor<TMappableNameObject>;

template <typename TMappable>
concept CMappable =
    (CStaticStruct<TMappable> || CComponent<TMappable> || CActor<TMappable> || CMappableNameObject<TMappable>);

template <typename TSubsystem>
concept CSubsystem =
    CClass<TSubsystem> &&
    std::derived_from<TSubsystem, USubsystem>;

template <typename TEngineSubsystem>
concept CEngineSubsystem =
    CSubsystem<TEngineSubsystem> &&
    std::derived_from<TEngineSubsystem, UEngineSubsystem>;

#if WITH_EDITOR // defined in an auto-generated header
    template <typename TEditorSubsystem>
    concept CEditorSubsystem =
        CSubsystem<TEditorSubsystem> &&
        std::derived_from<TEditorSubsystem, UEditorSubsystem>;
#endif

template <typename TSubsystemProvider>
concept CSubsystemProvider =
    CClass<TSubsystemProvider> &&
    requires (TSubsystemProvider subsystem_provider, UClass* uclass) {
        { subsystem_provider.template GetSubsystem<USubsystem>() } -> std::same_as<USubsystem*>;
        { subsystem_provider.GetSubsystemBase(nullptr) }; // can't use std::same_as<USubsystem*> because the type of the returned pointer might be derived from USubsystem
    } &&
    std::derived_from<std::remove_pointer_t<decltype(TSubsystemProvider().GetSubsystemBase(nullptr))>, USubsystem>;

//
// General-purpose functions for working with Unreal objects.
//

class SPCORE_API Unreal
{
public:
    Unreal() = delete;
    ~Unreal() = delete;

    //
    // Helper functions for static structs
    //

    template <CStruct TStruct>
    static UStruct* getStaticStruct()
    {
        return TStruct::StaticStruct();
    }

    template <CClass TClass>
    static UStruct* getStaticStruct()
    {
        return TClass::StaticClass();
    }

    template <CInterface TInterface>
    static UStruct* getStaticStruct()
    {
        return TInterface::UClassType::StaticClass();
    }

    template <CSpecialStruct TSpecialStruct>
    static UStruct* getStaticStruct()
    {
        return TBaseStructure<TSpecialStruct>::Get();
    }

    //
    // Helper function for static classes
    //

    template <CClass TClass>
    static UClass* getStaticClass()
    {
        return TClass::StaticClass();
    }

    template <CInterface TInterface>
    static UClass* getStaticClass()
    {
        return TInterface::UClassType::StaticClass();
    }

    //
    // Helper functions for getting types as strings
    //

    template <CReflectable TReflectable>
    static std::string getCppTypeAsString()
    {
        UStruct* ustruct = getStaticStruct<TReflectable>();
        return getCppTypeAsString(ustruct);
    }

    static std::string getTypeAsString(const UStruct* ustruct)
    {
        SP_ASSERT(ustruct);
        std::string str;
        if (ustruct->IsA(UUserDefinedStruct::StaticClass())) {
            str = getBlueprintTypeAsString(ustruct);
        } else if (ustruct->IsA(UScriptStruct::StaticClass())) {
            str = getCppTypeAsString(ustruct);
        } else if (ustruct->IsA(UClass::StaticClass())) {
            const UClass* uclass = static_cast<const UClass*>(ustruct);
            if (uclass->HasAnyClassFlags(EClassFlags::CLASS_Native)) {
                str = getCppTypeAsString(ustruct);
            } else {
                str = getBlueprintTypeAsString(ustruct);
            }
        } else {
            SP_ASSERT(false);
        }
        return str;
    }

    static std::string getCppTypeAsString(const UStruct* ustruct)
    {
        SP_ASSERT(ustruct);
        if (ustruct->IsA(UUserDefinedStruct::StaticClass())) {
            SP_ASSERT(false);
        } else if (ustruct->IsA(UScriptStruct::StaticClass())) {
            // pass
        } else if (ustruct->IsA(UClass::StaticClass())) {
            const UClass* uclass = static_cast<const UClass*>(ustruct);
            SP_ASSERT(uclass->HasAnyClassFlags(EClassFlags::CLASS_Native));
        } else {
            SP_ASSERT(false);
        }
        std::string str = toStdString(ustruct->GetPrefixCPP()) + getUnrealName(ustruct);
        str = Std::join(Std::tokenize(str, " "), "");

        SP_ASSERT(str != "");
        return str;
    }

    static std::string getCppTypeAsString(FProperty* property, bool fixed_size_array_element = false)
    {
        // FProperty::GetCPPType(&extended_type) fills extended_type with the template parameter suffix
        // (e.g., "<int32>") for container properties like FArrayProperty, FSetProperty, and FMapProperty,
        // and recurses into inner properties, so nested containers like TMap<FString, TArray<int32>> are
        // handled without any special-casing here. Unreal inserts a space before ">" when nesting template
        // closers (e.g. "TArray<TArray<int32> >") to work around an old MSVC parser limit, so we strip all
        // whitespace, which is a safe operation because C++ type names don't contain spaces.
        //
        // A fixed-size array property (e.g., float Foo[4]) is a single FProperty with ArrayDim > 1, and
        // GetCPPType(...) only returns the element type, so we append "[N]" unless the caller is asking
        // for the type of a single element.
        FString extended_type;
        FString type = property->GetCPPType(&extended_type);
        std::string str = toStdString(type + extended_type);
        str = Std::join(Std::tokenize(str, " "), "");
        if (property->ArrayDim > 1 && !fixed_size_array_element) {
            str += "[" + Std::toString(property->ArrayDim) + "]";
        }
        SP_ASSERT(str != "");
        return str;
    }

    static std::string getBlueprintTypeAsString(const UStruct* ustruct)
    {
        SP_ASSERT(ustruct);
        if (ustruct->IsA(UUserDefinedStruct::StaticClass())) {
            // pass
        } else if (ustruct->IsA(UScriptStruct::StaticClass())) {
            SP_ASSERT(false);
        } else if (ustruct->IsA(UClass::StaticClass())) {
            const UClass* uclass = static_cast<const UClass*>(ustruct);
            SP_ASSERT(!uclass->HasAnyClassFlags(EClassFlags::CLASS_Native)); // EClassFlags::CLASS_CompiledFromBlueprint is not always set in this case
        } else {
            SP_ASSERT(false);
        }
        std::string str = getUnrealName(ustruct);

        str.erase(0, str.find_first_not_of(" ")); // strip leading white space
        str.erase(str.find_last_not_of(" ") + 1); // strip trailing white space

        SP_ASSERT(str != "");
        return str;
    }

    //
    // Helper functions for working with enums
    //

    // Enum output, enum input

    template <typename TEnum>
    static constexpr auto getConstEnumValue(const TEnum src)
    {
        return static_cast<std::underlying_type_t<TEnum>>(src); // needed to assign existing enum values to new enum values
    }

    template <typename TEnum>
    static int64_t getEnumValue(TEnum src)
    {
        return static_cast<std::underlying_type_t<TEnum>>(src);
    }

    template <> int64_t getEnumValue<int32>(int32 src) { return src; } // needed for getEnumValue(0)
    template <> int64_t getEnumValue<int64>(int64 src) { return src; } // needed for getEnumValue(uenum->GetValueByName(...))

    template <typename TDestEnum, typename TSrcEnum>
    static TDestEnum getEnumValueAs(TSrcEnum src)
    {
        return static_cast<TDestEnum>(getEnumValue(src));
    }

    // Enum output, string input

    template <CEnum TEnum>
    static TEnum getEnumValueFromString(const std::string& string)
    {
        UEnum* uenum = StaticEnum<TEnum>();
        // We use GetValueByNameString(...) instead of GetValueByName(...), because for enum classes, UE registers each
        // name with its namespace (e.g., "ESpObjectFlags::RF_Transactional"), so the name without its namespace (e.g.,
        // "RF_Transactional") might not be registered. GetValueByNameString(...) handles both forms without
        // registering a new name.
        return getEnumValueAs<TEnum>(uenum->GetValueByNameString(toFString(string), EGetByNameFlags::ErrorIfNotFound));
    }

    template <typename TDestEnum, CEnum TEnum>
    static TDestEnum getEnumValueFromStringAs(const std::string& string)
    {
        return getEnumValueAs<TDestEnum>(getEnumValueFromString<TEnum>(string));
    }

    template <CEnum TEnum>
    static TEnum getCombinedEnumFlagValueFromStrings(const std::vector<std::string>& strings)
    {
        TEnum combined_value = getEnumValueAs<TEnum>(0);
        for (auto& string : strings) {
            combined_value |= getEnumValueFromString<TEnum>(string);
        }
        return combined_value;
    }

    template <typename TDestEnum, CEnum TEnum>
    static TDestEnum getCombinedEnumFlagValueFromStringsAs(const std::vector<std::string>& strings)
    {
        return getEnumValueAs<TDestEnum>(getCombinedEnumFlagValueFromStrings<TEnum>(strings));
    }

    // String output, enum input

    template <CEnum TEnum>
    static std::string getStringFromEnumValue(TEnum src)
    {
        return getStringFromEnumValueAs<TEnum>(src);
    }

    template <CEnum TEnum, typename TSrcEnum>
    static std::string getStringFromEnumValueAs(TSrcEnum src)
    {
        UEnum* uenum = StaticEnum<TEnum>();
        std::string str = toStdString(uenum->GetNameStringByValue(getEnumValue(src)));
        SP_ASSERT(str != "");
        return str;
    }

    template <CEnum TEnum>
    static std::vector<std::string> getStringsFromCombinedEnumFlagValue(TEnum src)
    {
        return getStringsFromCombinedEnumFlagValueAs<TEnum>(src);
    }

    template <CEnum TEnum, typename TSrcEnum>
    static std::vector<std::string> getStringsFromCombinedEnumFlagValueAs(TSrcEnum src)
    {
        UEnum* uenum = StaticEnum<TEnum>();
        return Std::tokenize(toStdString(uenum->GetValueOrBitfieldAsString(getEnumValue(src))), "| ");
    }

    //
    // Helper functions for getting subsystems, world can't be const because we may need to return it
    // directly in some specializations
    //

    template <CSubsystemProvider TSubsystemProvider>
    static TSubsystemProvider* getSubsystemProvider(UWorld* world) = delete;

    template <>
    ULocalPlayer* getSubsystemProvider<ULocalPlayer>(UWorld* world)
    {
        SP_ASSERT(world);
        APlayerController* player_controller = world->GetFirstPlayerController();
        SP_ASSERT(player_controller);
        ULocalPlayer* local_player = player_controller->GetLocalPlayer();
        SP_ASSERT(local_player);
        return local_player;
    }

    template <>
    UWorld* getSubsystemProvider<UWorld>(UWorld* world)
    {
        SP_ASSERT(world);
        return world;
    }

    //
    // Get engine subsystem, uclass can't be const because we need to pass it to GetEngineSubsystemBase(...)
    //

    template <CEngineSubsystem TEngineSubsystem>
    static TEngineSubsystem* getEngineSubsystemByType()
    {
        SP_ASSERT(GEngine);
        return GEngine->GetEngineSubsystem<TEngineSubsystem>();
    }

    static UEngineSubsystem* getEngineSubsystemByClass(UClass* uclass)
    {
        SP_ASSERT(GEngine);
        return GEngine->GetEngineSubsystemBase(uclass);
    }

    //
    // Get editor subsystem, uclass can't be const because we need to pass it to GetEditorSubsystemBase(...)
    //

    #if WITH_EDITOR // defined in an auto-generated header
        template <CEditorSubsystem TEditorSubsystem>
        static TEditorSubsystem* getEditorSubsystemByType()
        {
            SP_ASSERT(GEditor);
            return GEditor->GetEditorSubsystem<TEditorSubsystem>();
        }

        static UEditorSubsystem* getEditorSubsystemByClass(UClass* uclass)
        {
            SP_ASSERT(GEditor);
            return GEditor->GetEditorSubsystemBase(uclass);
        }
    #endif

    //
    // Get subsystem, world can't be const because we need to return it directly in some specializations, and
    // uclass can't be const because we need to pass it to GetSubsystemBase(...)
    //

    template <CSubsystem TSubsystem, CSubsystemProvider TSubsystemProvider>
    static TSubsystem* getSubsystemByType(UWorld* world)
    {
        return getSubsystemProvider<TSubsystemProvider>(world)->template GetSubsystem<TSubsystem>();
    }

    template <CSubsystemProvider TSubsystemProvider>
    static USubsystem* getSubsystemByClass(UWorld* world, UClass* uclass)
    {
        return getSubsystemProvider<TSubsystemProvider>(world)->GetSubsystemBase(uclass);
    }

    //
    // Helper functions for objects
    //

    static bool isValid(const UObject* uobject)
    {
        return uobject && uobject->IsValidLowLevelFast() && uobject->IsValidLowLevel() && IsValid(uobject);
    }

    template <CObject TObject>
    static bool isValid(const TWeakObjectPtr<TObject>& weak_object_ptr)
    {
        return weak_object_ptr.IsValid() && isValid(weak_object_ptr.Get());
    }

    template <CObject TObject>
    static bool isValid(const std::vector<TObject*>& objects)
    {
        return Std::all(objects | std::views::transform([](auto object) { return isValid(object); }));
    }

    template <CObject TObject>
    static bool isValid(const std::vector<TWeakObjectPtr<TObject>>& weak_object_ptrs)
    {
        return Std::all(weak_object_ptrs | std::views::transform([](const auto& weak_object_ptr) { return isValid(weak_object_ptr); }));
    }

    // Returns true if weak_object_ptr was assigned a non-null object and hasn't been reset since, even if the object is no longer valid.
    template <CObject TObject>
    static bool isSet(const TWeakObjectPtr<TObject>& weak_object_ptr)
    {
        return !weak_object_ptr.IsExplicitlyNull();
    }

    template <CObject TObject>
    static TObject* toPtr(TObject* object)
    {
        if (!isValid(object)) {
            return nullptr;
        }
        return object;
    }

    template <CObject TObject>
    static TObject* toPtr(const TWeakObjectPtr<TObject>& weak_object_ptr)
    {
        if (!isValid(weak_object_ptr)) {
            return nullptr;
        }
        return weak_object_ptr.Get();
    }

    template <CObject TObject>
    static std::vector<TObject*> toPtr(const std::vector<TObject*>& objects)
    {
        return Std::toVector<TObject*>(objects | std::views::transform([](auto object) { return toPtr(object); }));
    }

    template <CObject TObject>
    static std::vector<TObject*> toPtr(const std::vector<TWeakObjectPtr<TObject>>& weak_object_ptrs)
    {
        return Std::toVector<TObject*>(weak_object_ptrs | std::views::transform([](const auto& weak_object_ptr) { return toPtr(weak_object_ptr); }));
    }

    static std::vector<std::string> getTags(const AActor* actor)
    {
        SP_ASSERT(actor);
        return Std::toVector<std::string>(toStdVector(actor->Tags) | std::views::transform([](const auto& tag) { return toStdString(tag); }));
    }

    static std::vector<std::string> getTags(const UActorComponent* component)
    {
        SP_ASSERT(component);
        return Std::toVector<std::string>(toStdVector(component->ComponentTags) | std::views::transform([](const auto& tag) { return toStdString(tag); }));
    }

    static UWorld* getWorld(const UObject* world_context_object)
    {
        SP_ASSERT(world_context_object);
        UWorld* world = world_context_object->GetWorld();
        SP_ASSERT(world);
        return world;
    }

    // Returns nullptr if actor isn't in a PIE world, if it doesn't have an editor world counterpart (e.g., if it was
    // spawned during the PIE session), or if we're not in the editor.
    template <CActor TActor>
    static TActor* getEditorWorldCounterpartActor(TActor* actor)
    {
        SP_ASSERT(actor);
        #if WITH_EDITOR // defined in an auto-generated header
            return Cast<TActor>(EditorUtilities::GetEditorWorldCounterpartActor(actor));
        #else
            return nullptr;
        #endif
    }

    //
    // Helper functions for engine show flags
    //

    static TArray<FEngineShowFlagsSetting> getEngineShowFlagsSettings(const FEngineShowFlags& engine_show_flags)
    {
        struct EngineShowFlagsSink
        {
            const FEngineShowFlags& engine_show_flags_;
            TArray<FEngineShowFlagsSetting>& engine_show_flags_settings_;

            bool OnEngineShowFlag(uint32 index, const FString& name)
            {
                FEngineShowFlagsSetting engine_show_flags_setting;
                engine_show_flags_setting.ShowFlagName = name;
                engine_show_flags_setting.Enabled = engine_show_flags_.GetSingleFlag(index);
                engine_show_flags_settings_.Add(engine_show_flags_setting);
                return true;
            }

            bool OnCustomShowFlag(uint32 index, const FString& name)
            {
                return OnEngineShowFlag(index, name);
            }
        };

        TArray<FEngineShowFlagsSetting> engine_show_flags_settings;
        EngineShowFlagsSink engine_show_flags_sink{engine_show_flags, engine_show_flags_settings};
        FEngineShowFlags::IterateAllFlags(engine_show_flags_sink);
        return engine_show_flags_settings;
    }

    static void setEngineShowFlags(FEngineShowFlags& engine_show_flags, const TArray<FEngineShowFlagsSetting>& engine_show_flags_settings)
    {
        for (auto& engine_show_flags_setting : engine_show_flags_settings) {
            int32 index = FEngineShowFlags::FindIndexByName(toTCharPtr(engine_show_flags_setting.ShowFlagName));
            SP_ASSERT(index != INDEX_NONE);
            engine_show_flags.SetSingleFlag(index, engine_show_flags_setting.Enabled);
        }
    }

    //
    // Helper functions for console variables
    //

    static IConsoleVariable* findConsoleVariable(const std::string& name)
    {
        SP_ASSERT(IsInGameThread()); // see IConsoleManager.h
        return IConsoleManager::Get().FindConsoleVariable(toTCharPtr(name));
    }

    static IConsoleVariable* getConsoleVariable(const std::string& name)
    {
        IConsoleVariable* cvar = findConsoleVariable(name);
        SP_ASSERT(cvar);
        return cvar;
    }

    static bool getConsoleVariableValueAsBool(const IConsoleVariable* cvar)
    {
        SP_ASSERT(IsInGameThread()); // see IConsoleManager.h
        SP_ASSERT(cvar);
        return cvar->GetBool();
    }

    static bool getConsoleVariableValueAsBool(const std::string& name)
    {
        return getConsoleVariableValueAsBool(getConsoleVariable(name));
    }

    static int getConsoleVariableValueAsInt(const IConsoleVariable* cvar)
    {
        SP_ASSERT(IsInGameThread()); // see IConsoleManager.h
        SP_ASSERT(cvar);
        return cvar->GetInt();
    }

    static int getConsoleVariableValueAsInt(const std::string& name)
    {
        return getConsoleVariableValueAsInt(getConsoleVariable(name));
    }

    static float getConsoleVariableValueAsFloat(const IConsoleVariable* cvar)
    {
        SP_ASSERT(IsInGameThread()); // see IConsoleManager.h
        SP_ASSERT(cvar);
        return cvar->GetFloat();
    }

    static float getConsoleVariableValueAsFloat(const std::string& name)
    {
        return getConsoleVariableValueAsFloat(getConsoleVariable(name));
    }

    static std::string getConsoleVariableValueAsString(const IConsoleVariable* cvar)
    {
        SP_ASSERT(IsInGameThread()); // see IConsoleManager.h
        SP_ASSERT(cvar);
        return toStdString(cvar->GetString());
    }

    static std::string getConsoleVariableValueAsString(const std::string& name)
    {
        return getConsoleVariableValueAsString(getConsoleVariable(name));
    }

    // Returns "bool", "int", "float", or "string", see IConsoleVariable::IsVariableBool() in
    // Engine/Source/Runtime/Core/Public/HAL/IConsoleManager.h. Some console variables don't report their type, e.g., the
    // ShowFlag.* console variables (see FConsoleVariableBitRef in Engine/Source/Runtime/Core/Private/HAL/ConsoleManager.cpp),
    // but these console variables derive from FConsoleVariableExtendedData<int> and are intended to be accessed as ints,
    // so we return "int" in this case.
    static std::string getConsoleVariableTypeAsString(const IConsoleVariable* cvar)
    {
        SP_ASSERT(IsInGameThread()); // see IConsoleManager.h
        SP_ASSERT(cvar);
        if (cvar->IsVariableBool()) {
            return "bool";
        } else if (cvar->IsVariableInt()) {
            return "int";
        } else if (cvar->IsVariableFloat()) {
            return "float";
        } else if (cvar->IsVariableString()) {
            return "string";
        } else {
            return "int";
        }
    }

    static std::string getConsoleVariableTypeAsString(const std::string& name)
    {
        return getConsoleVariableTypeAsString(getConsoleVariable(name));
    }

    // The priority that the console variable was last set with.
    static EConsoleVariableFlags getConsoleVariableSetBy(const IConsoleVariable* cvar)
    {
        SP_ASSERT(IsInGameThread()); // see IConsoleManager.h
        SP_ASSERT(cvar);
        return static_cast<EConsoleVariableFlags>(cvar->GetFlags() & ECVF_SetByMask);
    }

    static EConsoleVariableFlags getConsoleVariableSetBy(const std::string& name)
    {
        return getConsoleVariableSetBy(getConsoleVariable(name));
    }

    template <CConsoleVariableValue TValue>
    static void setConsoleVariableValue(const std::string& name, const TValue& value, EConsoleVariableFlags set_by = ECVF_SetByCode, const std::string& tag = "")
    {
        setConsoleVariableValue(getConsoleVariable(name), value, set_by, tag);
    }

    // Unreal ignores attempts to set a console variable with a lower priority than the priority it was last set with
    // (see FConsoleVariableBase::CanChange(...) in Engine/Source/Runtime/Core/Private/HAL/ConsoleManager.cpp).
    template <CConsoleVariableValue TValue>
    static void setConsoleVariableValue(IConsoleVariable* cvar, const TValue& value, EConsoleVariableFlags set_by = ECVF_SetByCode, const std::string& tag = "")
    {
        SP_ASSERT(IsInGameThread()); // see IConsoleManager.h
        SP_ASSERT(cvar);
        cvar->Set(value, set_by, createFName(tag));
    }

    // Overload resolution prefers this non-template function over the template function above when TValue is std::string.
    static void setConsoleVariableValue(IConsoleVariable* cvar, const std::string& value, EConsoleVariableFlags set_by = ECVF_SetByCode, const std::string& tag = "")
    {
        SP_ASSERT(IsInGameThread()); // see IConsoleManager.h
        SP_ASSERT(cvar);
        cvar->Set(toTCharPtr(value), set_by, createFName(tag));
    }

    template <CConsoleVariableValue TValue>
    static void setConsoleVariableValueWithCurrentPriority(IConsoleVariable* cvar, const TValue& value, const std::string& tag = "")
    {
        setConsoleVariableValue(cvar, value, getConsoleVariableSetBy(cvar), tag);
    }

    template <CConsoleVariableValue TValue>
    static void setConsoleVariableValueWithCurrentPriority(const std::string& name, const TValue& value, const std::string& tag = "")
    {
        setConsoleVariableValueWithCurrentPriority(getConsoleVariable(name), value, tag);
    }

    //
    // Container conversion functions
    //

    template <typename TValue>
    static std::vector<TValue> toStdVector(const TArray<TValue>& src)
    {
        std::vector<TValue> dest;
        for (auto& s : src) {
            dest.push_back(s);
        }
        return dest;
    }

    template <typename TDestValue, typename TSrcValue>
    static std::vector<TDestValue> toStdVectorOf(const TArray<TSrcValue>& src)
    {
        std::vector<TDestValue> dest;
        for (auto& s : src) {
            dest.push_back(s);
        }
        return dest;
    }

    template <typename TValue>
    static TArray<TValue> toTArray(const std::vector<TValue>& src)
    {
        TArray<TValue> dest;
        for (auto& s : src) {
            dest.Add(s);
        }
        return dest;
    }

    template <typename TDestValue, typename TValue>
    static TArray<TDestValue> toTArrayOf(const std::vector<TValue>& src)
    {
        TArray<TDestValue> dest;
        for (auto& s : src) {
            dest.Add(s);
        }
        return dest;
    }

    template <typename TKey, typename TValue>
    static std::map<TKey, TValue> toStdMap(const TMap<TKey, TValue>& src)
    {
        std::map<TKey, TValue> dest;
        for (auto& [k, v] : src) {
            Std::insert(dest, k, v);
        }
        return dest;
    }

    template <typename TKey, typename TValue>
    static TMap<TKey, TValue> toTMap(const std::map<TKey, TValue>& src)
    {
        TMap<TKey, TValue> dest;
        for (auto& [k, v] : src) {
            dest.Add(k, v);
        }
        return dest;
    }

    //
    // String conversion functions
    //

    static std::string toStdString(const FName& str)
    {
        return toStdString(str.ToString()); // str.ToString() converts FName to FString
    }

    static std::string toStdString(const FString& str)
    {
        return std::string(TCHAR_TO_UTF8(*str)); // the * operator for FString returns a pointer to the underlying TCHAR array
    }

    static std::string toStdString(const FText& str)
    {
        return toStdString(str.ToString()); // str.ToString() converts FText to FString
    }

    static std::string toStdString(const TCHAR* str)
    {
        SP_ASSERT(str);
        return std::string(TCHAR_TO_UTF8(str));
    }

    static FString toFString(const std::string& str)
    {
        return FString(UTF8_TO_TCHAR(str.c_str()));
    }

    static FText toFText(const FString& str)
    {
        return FText::FromString(str);
    }

    static FText toFText(const std::string& str)
    {
        return toFText(toFString(str));
    }

    static FText toFText(const char* str)
    {
        SP_ASSERT(str);
        return toFText(std::string(str));
    }

    struct FStringContainer
    {
        FStringContainer() = delete;
        FStringContainer(const std::string& str) { str_ = toFString(str); }
        FStringContainer(const FString& str) { str_ = str; }
        FStringContainer(const char* str) { str_ = str; }

        operator const TCHAR* () const { return *str_; }
        operator FStringView () const { return str_; }

        FString str_;
    };

    template <typename TStr> requires
        std::constructible_from<FStringContainer, TStr>
    static Unreal::FStringContainer toTCharPtr(TStr&& str)
    {
        return FStringContainer(std::forward<TStr>(str));
    }

    template <typename TStr> requires
        std::constructible_from<FStringContainer, TStr>
    static Unreal::FStringContainer toFStringView(TStr&& str)
    {
        return FStringContainer(std::forward<TStr>(str));
    }

    //
    // Name helpers. FNames compare case-insensitively, and the spelling returned by FName::ToString() and
    // UObject::GetName() can differ across builds (e.g., outside the editor, FName("Result").ToString() returns
    // "result" if some other code registered FName("result") first, but inside the editor, it returns "Result").
    // So we always use isNamed(...) to compare names, and we only use getUnrealName(...) to return names as
    // output. We use createFName(...) only when we intend to register a new name, and getFName(...) to look up an
    // existing name without registering it.
    //

    static FName createFName(const FString& name)
    {
        return FName(*name, FNAME_Add);
    }

    static FName createFName(const std::string& name)
    {
        return createFName(toFString(name));
    }

    static FName createFName(const char* name)
    {
        SP_ASSERT(name);
        return createFName(std::string(name));
    }

    static FName getFName(const FString& name)
    {
        FName fname = FName(*name, FNAME_Find); // use FNAME_Find to avoid registering a new name
        SP_ASSERT(!fname.IsNone());
        return fname;
    }

    static FName getFName(const std::string& name)
    {
        return getFName(toFString(name));
    }

    static FName getFName(const char* name)
    {
        SP_ASSERT(name);
        return getFName(std::string(name));
    }

    template <CFNameObject TFNameObject>
    static FName getFName(const TFNameObject* fname_object)
    {
        SP_ASSERT(fname_object);
        return fname_object->GetFName();
    }

    template <CNameIsFNameObject TNameIsFNameObject>
    static FName getFName(const TNameIsFNameObject* name_is_fname_object)
    {
        SP_ASSERT(name_is_fname_object);
        return name_is_fname_object->GetName();
    }

    template <CNameIsFStringObject TNameIsFStringObject>
    static FName getFName(const TNameIsFStringObject* name_is_fstring_object)
    {
        SP_ASSERT(name_is_fstring_object);
        return getFName(name_is_fstring_object->GetName());
    }

    static bool isNamed(const FName& fname, const std::string& name)
    {
        // FName::operator==(const TCHAR*) compares case-insensitively without registering a new name.
        FString name_fstring = toFString(name);
        return fname == *name_fstring;
    }

    template <CNameableObject TNameableObject>
    static bool isNamed(const TNameableObject* nameable_object, const std::string& name)
    {
        return isNamed(getFName(nameable_object), name);
    }

    static std::string getUnrealName(const FName& name)
    {
        return toStdString(name);
    }

    template <CNameableObject TNameableObject>
    static std::string getUnrealName(const TNameableObject* nameable_object)
    {
        return getUnrealName(getFName(nameable_object));
    }

    // Unlike getUnrealName(...), which is only unique within an actor's level, getUnrealIdString(...) is unique within
    // a world, and is the same in the editor, in a PIE game, and in a standalone game. It isn't intended to be
    // human-readable, e.g., "/Game/Maps/Apartment_Lighting.Apartment_Lighting:PersistentLevel.StaticMeshActor_3".

    static std::string getUnrealIdString(const AActor* actor)
    {
        SP_ASSERT(actor);

        UWorld* world = actor->GetWorld();
        SP_ASSERT(world);
        SP_ASSERT(!world->IsPreviewWorld());
        SP_ASSERT(GEngine->GetWorldContextFromWorld(world));

        FSoftObjectPath soft_object_path = FSoftObjectPath(actor);

        FString asset_path_string = soft_object_path.GetAssetPathString();
        FString sub_path_string = soft_object_path.GetSubPathString();
        FString non_pie_asset_path_string;

        if (world->IsEditorWorld() && world->IsGameWorld()) {
            FString pie_prefix = UWorld::BuildPIEPackagePrefix(actor->GetOutermost()->GetPIEInstanceID());
            non_pie_asset_path_string = UWorld::StripPIEPrefixFromPackageName(asset_path_string, pie_prefix);
        } else {
            non_pie_asset_path_string = asset_path_string;
        }

        return toStdString(non_pie_asset_path_string + ":" + sub_path_string);
    }
};
