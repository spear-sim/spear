//
// Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
// Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
//

#pragma once

#include <Containers/UnrealString.h> // FString
#include <DynamicRHI.h>              // GDynamicRHI, RHIGetMemoryStats
#include <HAL/Platform.h>            // uint64
#include <Kismet/BlueprintFunctionLibrary.h>
#include <RHIStats.h>                // FRHIMemoryStats
#include <UObject/ObjectMacros.h>    // GENERATED_BODY, UCLASS, UFUNCTION, UPROPERTY, USTRUCT

#include "SpCore/Assert.h"

#include "SpDynamicRHI.generated.h"

//
// This struct is intended to be identical to Unreal's FRHIMemoryStats struct, see
// Engine/Source/Runtime/RHI/Public/RHIStats.h (UE 5.8).
//

USTRUCT(BlueprintType)
struct FSpRHIMemoryStats
{
    GENERATED_BODY()

    // Budget assigned by the OS/driver. Total memory the app should use.
    UPROPERTY()
    uint64 BudgetLocal = 0; // GPU VRAM budget

    UPROPERTY()
    uint64 BudgetSystem = 0; // System/host memory budget

    // Currently used memory.
    UPROPERTY()
    uint64 UsedLocal = 0; // GPU VRAM used

    UPROPERTY()
    uint64 UsedSystem = 0; // System/host memory used

    // Over-budget memory.
    UPROPERTY()
    uint64 DemotedLocal = 0;

    UPROPERTY()
    uint64 DemotedSystem = 0;

    // Available memory within budget.
    UPROPERTY()
    uint64 AvailableLocal = 0;

    UPROPERTY()
    uint64 AvailableSystem = 0;
};

//
// Functions in this file wrap the global functions in Engine/Source/Runtime/RHI/Public/DynamicRHI.h.
//

UCLASS()
class USpDynamicRHI : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:

    UFUNCTION(BlueprintCallable, Category="SPEAR")
    static FString GetName()
    {
        SP_ASSERT(GDynamicRHI);
        return GDynamicRHI->GetName(); // returns const TCHAR* (e.g., "D3D12"), not an FName, so there is no need to use Unreal::getUnrealName(...)
    }

    UFUNCTION()
    static FSpRHIMemoryStats RHIGetMemoryStats() // uint64 not supported for BlueprintCallable
    {
        FSpRHIMemoryStats stats;

        FRHIMemoryStats rhi_memory_stats;
        ::RHIGetMemoryStats(rhi_memory_stats);

        stats.BudgetLocal     = rhi_memory_stats.BudgetLocal;
        stats.BudgetSystem    = rhi_memory_stats.BudgetSystem;
        stats.UsedLocal       = rhi_memory_stats.UsedLocal;
        stats.UsedSystem      = rhi_memory_stats.UsedSystem;
        stats.DemotedLocal    = rhi_memory_stats.DemotedLocal;
        stats.DemotedSystem   = rhi_memory_stats.DemotedSystem;
        stats.AvailableLocal  = rhi_memory_stats.AvailableLocal;
        stats.AvailableSystem = rhi_memory_stats.AvailableSystem;
        return stats;
    }
};
