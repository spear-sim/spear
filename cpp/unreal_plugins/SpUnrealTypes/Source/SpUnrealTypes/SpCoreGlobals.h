//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <CoreGlobals.h>          // IsRunningCommandlet
#include <Kismet/BlueprintFunctionLibrary.h>
#include <UObject/ObjectMacros.h> // GENERATED_BODY, UCLASS, UFUNCTION

#include "SpCoreGlobals.generated.h"

UCLASS()
class USpCoreGlobals : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static bool IsRunningCommandlet()
    {
        #if WITH_EDITOR // defined in an auto-generated header
            return ::IsRunningCommandlet();
        #else
            return false;
        #endif
    }
};
