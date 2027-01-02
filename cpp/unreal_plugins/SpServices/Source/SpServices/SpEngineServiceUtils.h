//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Kismet/BlueprintFunctionLibrary.h>
#include <Modules/ModuleManager.h>
#include <UObject/ObjectMacros.h> // GENERATED_BODY, UCLASS, UFUNCTION

#include "SpCore/Assert.h"

// needed to use SpServices::engine_service_ (sorted from low-level to high-level)
#include "SpServices/RpcServer.h"
#include "SpServices/EngineService.h"
#include "SpServices/SpServices.h"

#include "SpEngineServiceUtils.generated.h"

UCLASS()
class USpEngineServiceUtils : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static void ExecuteEditorPostTransaction()
    {
        SpServices* sp_services = FModuleManager::Get().GetModulePtr<SpServices>("SpServices");
        SP_ASSERT(sp_services);
        SP_ASSERT(sp_services->isInitialized());
        sp_services->engine_service_->executeEditorPostTransaction();
    }
};
