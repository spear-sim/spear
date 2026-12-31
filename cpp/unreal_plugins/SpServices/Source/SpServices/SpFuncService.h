//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <map>
#include <memory> // std::unique_ptr
#include <string>

#include <Components/SceneComponent.h>
#include <GameFramework/Actor.h>
#include <UObject/Object.h> // UObject

#include "SpCore/Assert.h"
#include "SpCore/Log.h"
#include "SpCore/SpArray.h"
#include "SpCore/SpFuncComponent.h"
#include "SpCore/UnrealUtils.h"

#include "SpServices/EntryPointBinder.h"
#include "SpServices/Service.h"
#include "SpServices/SharedMemoryService.h"

class SpFuncService : public Service
{
public:
    SpFuncService() = delete;
    SpFuncService(CUnrealEntryPointBinder auto* unreal_entry_point_binder, SharedMemoryService* shared_memory_service)
    {
        SP_LOG_CURRENT_FUNCTION();

        SP_ASSERT(unreal_entry_point_binder);
        SP_ASSERT(shared_memory_service);

        shared_memory_service_ = shared_memory_service;

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("sp_func_service", "has_functions", [this](SpHandle& uobject) -> bool {

            UObject* uobject_ptr = UnrealUtils::toPtr<UObject>(uobject);
            USpFuncComponent* sp_func_component = getSpFuncComponent(uobject_ptr);

            return sp_func_component && !sp_func_component->getFuncNames().empty();
        });

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("sp_func_service", "get_function_names", [this](SpHandle& uobject) -> std::vector<std::string> {

            UObject* uobject_ptr = UnrealUtils::toPtr<UObject>(uobject);
            USpFuncComponent* sp_func_component = getSpFuncComponent(uobject_ptr);
            SP_ASSERT(sp_func_component);

            return sp_func_component->getFuncNames();
        });

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("sp_func_service", "get_shared_memory_views", [this](SpHandle& uobject) -> std::map<std::string, SpArraySharedMemoryView> {

            UObject* uobject_ptr = UnrealUtils::toPtr<UObject>(uobject);
            USpFuncComponent* sp_func_component = getSpFuncComponent(uobject_ptr);
            SP_ASSERT(sp_func_component);

            return sp_func_component->getSharedMemoryViews();
        });

        unreal_entry_point_binder->bindFuncToExecuteOnGameThread("sp_func_service", "call_function", [this](SpHandle& uobject, std::string& function_name, SpFuncDataBundle& args) -> SpFuncDataBundle {

            UObject* uobject_ptr = UnrealUtils::toPtr<UObject>(uobject);
            USpFuncComponent* sp_func_component = getSpFuncComponent(uobject_ptr);
            SP_ASSERT(sp_func_component);

            // resolve references to shared memory
            SpArrayUtils::resolve(args.packed_arrays_, shared_memory_service_->getSharedMemoryViews());

            // validate args, call SpFunc, validate return values
            SpArrayUtils::validate(args.packed_arrays_, SpArraySharedMemoryUsageFlags::Arg);
            SpFuncDataBundle return_values = sp_func_component->callFunc(function_name, args);
            SpArrayUtils::validate(return_values.packed_arrays_, SpArraySharedMemoryUsageFlags::ReturnValue);

            return return_values;
        });
    }

    ~SpFuncService() override
    {
        SP_LOG_CURRENT_FUNCTION();
    }

    template <CUnrealEntryPointBinder TEntryPointBinder>
    static std::unique_ptr<SpFuncService> create(TEntryPointBinder* unreal_entry_point_binder, SharedMemoryService* shared_memory_service);

private:
    static USpFuncComponent* getSpFuncComponent(const UObject* uobject)
    {
        SP_ASSERT(uobject);

        std::vector<USpFuncComponent*> sp_func_components;
        if (uobject->IsA(AActor::StaticClass())) {
            AActor* actor = const_cast<AActor*>(static_cast<const AActor*>(uobject));
            bool include_all_descendants = false;
            sp_func_components = UnrealUtils::getChildrenComponentsByType<USpFuncComponent>(actor, include_all_descendants);
        } else if (uobject->IsA(USceneComponent::StaticClass())) {
            USceneComponent* component = const_cast<USceneComponent*>(static_cast<const USceneComponent*>(uobject));
            bool include_all_descendants = false;
            sp_func_components = UnrealUtils::getChildrenComponentsByType<USpFuncComponent>(component, include_all_descendants);
        }

        if (sp_func_components.empty()) {
            return nullptr;
        } else {
            SP_ASSERT(sp_func_components.size() == 1);
            return sp_func_components.at(0);
        }
    }

    SharedMemoryService* shared_memory_service_ = nullptr;
};
