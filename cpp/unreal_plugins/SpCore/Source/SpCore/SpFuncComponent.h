//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <functional>  // std::function
#include <map>
#include <string>
#include <vector>

#include <Components/SceneComponent.h>
#include <Containers/Array.h>
#include <Containers/UnrealString.h> // FString
#include <HAL/Platform.h>            // SPCORE_API
#include <UObject/ObjectMacros.h>    // GENERATED_BODY, UCLASS, UPROPERTY

#include "SpCore/FuncRegistry.h"
#include "SpCore/SpArray.h"
#include "SpCore/SpTypes.h"

#include "SpFuncComponent.generated.h"

// USpFuncComponent is always created in its parent's constructor, so it is Transient and isn't saved, and it doesn't
// have meta=(BlueprintSpawnableComponent), so it can't be added with the "+Add" button in the editor. Its properties
// are still displayed when its parent is selected, because UPROPERTYs that point to components are instanced.
UCLASS(Transient, ClassGroup="SPEAR", HideCategories=(Activation, AssetUserData, Collision, Cooking, LOD, Navigation, Physics, Rendering, Tags))
class SPCORE_API USpFuncComponent : public USceneComponent
{
    GENERATED_BODY()
public:
    // UObject interface
    void PostInitProperties() override;

    // UActorComponent interface
    void BeginPlay() override;
    void EndPlay(const EEndPlayReason::Type end_play_reason) override;

    // typically called by the owning actor or component to register/unregister an SpFunc
    void registerSharedMemoryView(const SpArraySharedMemoryView& shared_memory_view);
    void unregisterSharedMemoryView(const SpArraySharedMemoryView& shared_memory_view);
    void registerFunc(const std::string& func_name, const std::function<SpFuncDataBundle(SpFuncDataBundle&)>& func);
    void unregisterFunc(const std::string& func_name);

    // typically called by code that wants to call an SpFunc
    std::vector<std::string> getFuncNames() const;
    std::map<std::string, SpArraySharedMemoryView> getSharedMemoryViews() const;
    SpFuncDataBundle callFunc(const std::string& func_name, SpFuncDataBundle& args);

private:
    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    FString SpFuncComponentPtr;

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    TArray<FString> FuncNames;

    UPROPERTY(Transient, VisibleAnywhere, Category="SPEAR")
    TArray<FString> SharedMemoryViewNames;

    FuncRegistry<SpFuncDataBundle, SpFuncDataBundle&> funcs_;
    std::map<std::string, SpArraySharedMemoryView> shared_memory_views_;
};
